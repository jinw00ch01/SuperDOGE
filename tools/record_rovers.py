#!/usr/bin/env python3
"""로버마다 추적 카메라 영상을 처음부터 MISSION_COMPLETE 까지 mp4 로 저장한다.

    source ~/dev_ws/rover_ws/env.sh && source ~/dev_ws/rover_ws/install/setup.bash
    python3 tools/record_rovers.py <저장 폴더> [--rovers rover_1 rover_2 rover_3] [--fps 20]

스택(mvp_multi.launch.py)을 띄우기 전이나 띄운 직후에 실행한다. 영상 서버
(hud_video_node, 127.0.0.1:8090)에서 각 로버의 추적 카메라 MJPEG 를 받아 ffmpeg 로 넘긴다.

  · 시간축은 시뮬레이션 시각이다 (odom 의 stamp). 시뮬레이터가 실시간보다 느려도
    영상은 실제 속도로 재생된다. 시뮬레이션 1/fps 초마다 그때의 최신 장을 한 장씩 쓴다.
  · 왼쪽 위에 로버 이름 · 임무 단계 · 수집 수 · 시뮬레이션 시각을 얹는다.
  · 그 로버가 MISSION_COMPLETE 가 되고 tail 초(시뮬레이션) 뒤에 그 로버의 파일을 닫는다.
  · 인코더는 GPU 의 NVENC(h264_nvenc) — 시뮬레이터와 같은 CPU 를 덜 쓴다. 없으면 libx264.

추적 카메라는 보는 쪽이 있을 때만 그려지므로(camera gate), 녹화하는 동안은 로버 3 대의
추적 카메라를 모두 그린다 — 녹화하지 않을 때보다 시뮬레이터가 느려진다.
"""
from __future__ import annotations

import argparse
import os
import subprocess
import threading
import time
import urllib.request

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from isaac_interfaces.msg import MissionState

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"


def _encoder() -> list:
    try:
        r = subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "lavfi",
                            "-i", "nullsrc=s=256x256:d=0.1", "-c:v", "h264_nvenc",
                            "-f", "null", "-"], capture_output=True, timeout=20)
        if r.returncode == 0:
            return ["-c:v", "h264_nvenc", "-preset", "p5", "-cq", "21"]
    except Exception:
        pass
    return ["-c:v", "libx264", "-preset", "veryfast", "-crf", "21"]


class Rover:
    def __init__(self, ns: str, out_dir: str, fps: float, enc: list, tail: float) -> None:
        self.ns, self.fps, self.tail = ns, fps, tail
        self.path = os.path.join(out_dir, f"{ns}.mp4")
        self.text_path = os.path.join(out_dir, f".{ns}_overlay.txt")
        self.jpeg = None
        self.lock = threading.Lock()
        self.phase, self.collected, self.goal = "-", 0, 0
        self.t0 = None            # 첫 장을 쓴 시뮬레이션 시각
        self.next_t = None
        self.done_at = None
        self.frames = 0
        self.closed = False
        self._write_text(0.0)
        vf = (f"drawtext=fontfile={FONT}:textfile={self.text_path}:reload=1:"
              "x=16:y=16:fontsize=28:fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=8")
        self.ff = subprocess.Popen(
            ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
             "-f", "image2pipe", "-framerate", f"{fps:g}", "-c:v", "mjpeg", "-i", "-",
             "-vf", vf, *enc, "-pix_fmt", "yuv420p", "-movflags", "+faststart", self.path],
            stdin=subprocess.PIPE)

    def _write_text(self, t: float) -> None:
        goal = f"/{self.goal}" if self.goal else ""
        txt = f"{self.ns}  {self.phase}  collected {self.collected}{goal}  t={t:5.0f}s"
        tmp = self.text_path + ".tmp"
        with open(tmp, "w") as f:
            f.write(txt)
        os.replace(tmp, self.text_path)      # drawtext 가 반쯤 쓴 파일을 읽지 않게

    def read_stream(self, port: int, stop: threading.Event) -> None:
        url = f"http://127.0.0.1:{port}/stream?topic=/{self.ns}/camera/chase/image_raw"
        while not stop.is_set() and not self.closed:
            try:
                r = urllib.request.urlopen(url, timeout=10)
                buf = b""
                while not stop.is_set() and not self.closed:
                    chunk = r.read1(65536)
                    if not chunk:
                        break
                    buf += chunk
                    while True:          # JPEG 하나 = FFD8 … FFD9
                        a = buf.find(b"\xff\xd8")
                        b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                        if a < 0 or b < 0:
                            break
                        with self.lock:
                            self.jpeg = buf[a:b + 2]
                        buf = buf[b + 2:]
                    if len(buf) > 8_000_000:
                        buf = b""
                r.close()
            except Exception:
                time.sleep(1.0)          # 영상 서버가 아직 없음 / 끊김 — 다시

    def on_sim_time(self, t: float) -> None:
        if self.closed:
            return
        with self.lock:
            jpeg = self.jpeg
        if jpeg is None:
            return
        if self.next_t is None:
            self.t0 = self.next_t = t
        # 시뮬레이션 시각이 다음 장 차례를 넘었으면 (밀렸으면 여러 장) 최신 장을 쓴다.
        while self.next_t <= t:
            self._write_text(self.next_t - self.t0)
            try:
                self.ff.stdin.write(jpeg)
            except (BrokenPipeError, ValueError):
                self.close()
                return
            self.frames += 1
            self.next_t += 1.0 / self.fps
        if self.done_at is not None and t - self.done_at >= self.tail:
            self.close()

    def on_state(self, msg: MissionState, t: float) -> None:
        self.phase = msg.state or "-"
        self.collected, self.goal = int(msg.collected_count), int(msg.collection_goal)
        if self.phase == "MISSION_COMPLETE" and self.done_at is None and t is not None:
            self.done_at = t

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        try:
            self.ff.stdin.close()
            self.ff.wait(timeout=60)
        except Exception:
            pass
        try:
            os.remove(self.text_path)
        except OSError:
            pass


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("out_dir")
    ap.add_argument("--rovers", nargs="+", default=["rover_1", "rover_2", "rover_3"])
    ap.add_argument("--fps", type=float, default=20.0)
    ap.add_argument("--port", type=int, default=int(os.environ.get("WEB_VIDEO_PORT", "8090")))
    ap.add_argument("--tail", type=float, default=3.0, help="MISSION_COMPLETE 뒤 더 찍을 시뮬레이션 초")
    ap.add_argument("--max-wall", type=float, default=3 * 3600.0, help="이만큼(실제 초) 지나면 그만")
    ap.add_argument("--stop-sim", type=float, default=0.0,
                    help="시뮬레이션 시각이 이 값(초)이 되면 MISSION_COMPLETE 를 기다리지 않고 멈춤")
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    enc = _encoder()
    print(f"[record] 인코더 {enc[1]}, {a.fps:g} fps (시뮬레이션 시각 기준) → {a.out_dir}", flush=True)
    rovers = {ns: Rover(ns, a.out_dir, a.fps, enc, a.tail) for ns in a.rovers}
    stop = threading.Event()
    for r in rovers.values():
        threading.Thread(target=r.read_stream, args=(a.port, stop), daemon=True).start()

    rclpy.init()
    node = Node("record_rovers")
    sim_t = {}

    def on_odom(ns, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        sim_t[ns] = t
        rovers[ns].on_sim_time(t)

    for ns in a.rovers:
        node.create_subscription(Odometry, f"/{ns}/ground_truth/odom",
                                 lambda m, ns=ns: on_odom(ns, m), qos_profile_sensor_data)
        node.create_subscription(MissionState, f"/{ns}/mission/state",
                                 lambda m, ns=ns: rovers[ns].on_state(m, sim_t.get(ns)), 10)
    start, last_note = time.time(), 0.0
    try:
        while rclpy.ok() and not all(r.closed for r in rovers.values()):
            rclpy.spin_once(node, timeout_sec=0.1)
            if a.stop_sim > 0 and sim_t and min(sim_t.values()) >= a.stop_sim:
                print(f"[record] 시뮬레이션 {a.stop_sim:g} 초 — 멈춤", flush=True)
                break
            if time.time() - start > a.max_wall:
                print("[record] 시간 제한 — 지금까지 찍은 것으로 닫는다", flush=True)
                break
            if time.time() - last_note > 60.0:
                last_note = time.time()
                print("[record] " + ", ".join(
                    f"{ns} {r.phase} {r.collected} 수집 · {r.frames}장"
                    + (" (끝)" if r.closed else "") for ns, r in rovers.items()), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        for r in rovers.values():
            r.close()
        for ns, r in rovers.items():
            size = os.path.getsize(r.path) / 1e6 if os.path.exists(r.path) else 0.0
            print(f"[record] {r.path}: {r.frames}장 = {r.frames / a.fps:.0f} 초, {size:.0f} MB",
                  flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
