#!/usr/bin/env python3
"""Web HUD 화면을 처음부터 MISSION_COMPLETE 까지 mp4 로 녹화한다 (이 PC 에서, 화면 없이).

    source ~/dev_ws/rover_ws/env.sh && source ~/dev_ws/rover_ws/install/setup.bash
    PYTHONPATH=~/dev_ws/rover_ws/venv/lib/python3.12/site-packages:$PYTHONPATH \\
        python3 tools/record_hud.py <저장 파일.mp4> [--rover rover_1] [--size 1920x1080]

스택을 띄우기 전에 실행해 두면 된다. 화면 없는 Chrome(임시 프로필)이 HUD
(http://localhost:8088/?rover=<로버>)를 열고, DevTools 의 화면 전송(Page.startScreencast)으로
받은 장을 ffmpeg(h264_nvenc, 없으면 libx264)에 넘긴다. HUD 가 아직 안 떴으면 뜰 때까지 다시 연다.

  · 시간축은 시뮬레이션 시각(그 로버 odom 의 stamp)이다 — 시뮬레이터가 느려도 실제 속도로
    재생된다. 시뮬레이션이 시작되기 전(로딩 중)은 담지 않는다. --timebase wall 이면 벽시계.
  · 그 로버가 MISSION_COMPLETE 가 되고 --tail 초 뒤 멈춘다 (--until all 이면 모든 로버).
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import shutil
import socket
import subprocess
import tempfile
import threading
import time
import urllib.request

import rclpy
import simple_websocket
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from isaac_interfaces.msg import MissionState


def _free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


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


class Screencast:
    """화면 없는 Chrome 의 탭 하나를 열어 두고, 그려질 때마다 JPEG 를 받아 latest 에 둔다."""

    def __init__(self, url: str, w: int, h: int, quality: int, hide_address: bool = False) -> None:
        self.hide_address = hide_address
        self.url, self.w, self.h, self.quality = url, w, h, quality
        self.latest = None
        self.lock = threading.Lock()
        self.frames_in = 0
        self.port = _free_port()
        self.profile = tempfile.mkdtemp(prefix="hud_rec_chrome_")
        chrome = shutil.which("google-chrome") or shutil.which("chromium") or "google-chrome"
        self.proc = subprocess.Popen(
            [chrome, "--headless=new", f"--remote-debugging-port={self.port}",
             f"--user-data-dir={self.profile}", f"--window-size={w},{h}",
             "--no-first-run", "--no-default-browser-check", "--hide-scrollbars",
             "--mute-audio", "--disable-background-timer-throttling",
             "--disable-renderer-backgrounding", "--disable-backgrounding-occluded-windows",
             "about:blank"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.ws = None
        self._id = 0
        self._pending = {}
        self.stop = threading.Event()

    def _send(self, method: str, params=None) -> None:
        self._id += 1
        self.ws.send(json.dumps({"id": self._id, "method": method, "params": params or {}}))

    def run(self) -> None:
        base = f"http://127.0.0.1:{self.port}"
        for _ in range(60):
            try:
                urllib.request.urlopen(base + "/json/version", timeout=2).read()
                break
            except Exception:
                time.sleep(0.5)
        tab = json.loads(urllib.request.urlopen(
            urllib.request.Request(base + "/json/new?about:blank", method="PUT"), timeout=10).read())
        self.ws = simple_websocket.Client.connect(tab["webSocketDebuggerUrl"], max_message_size=None)
        self._send("Page.enable")
        self._send("Emulation.setDeviceMetricsOverride",
                   {"width": self.w, "height": self.h, "deviceScaleFactor": 1, "mobile": False})
        # HUD 가 뜰 때까지 기다렸다가 연다 (스택보다 먼저 실행해 두는 경우).
        hud = self.url.split("/?")[0] + "/api/info"
        while not self.stop.is_set():
            try:
                urllib.request.urlopen(hud, timeout=2).read()
                break
            except Exception:
                time.sleep(1.0)
        if self.hide_address:
            # 접속 주소 알약(이 PC 의 IP, 인터넷 주소)을 영상에 담지 않는다 — 공개할 영상용.
            css = "#url-pill,#url-pill-pub{display:none !important}"
            self._send("Page.addScriptToEvaluateOnNewDocument", {"source": (
                "document.addEventListener('DOMContentLoaded',()=>{const s=document.createElement('style');"
                f"s.textContent='{css}';document.head.appendChild(s);}});")})
        self._send("Page.navigate", {"url": self.url})
        self._send("Page.startScreencast", {"format": "jpeg", "quality": self.quality,
                                            "maxWidth": self.w, "maxHeight": self.h,
                                            "everyNthFrame": 1})
        print(f"[record-hud] HUD 열림: {self.url}", flush=True)
        while not self.stop.is_set():
            try:
                m = self.ws.receive(timeout=1.0)
            except Exception:
                break
            if m is None:
                continue
            msg = json.loads(m)
            if msg.get("method") == "Page.screencastFrame":
                p = msg["params"]
                self._send("Page.screencastFrameAck", {"sessionId": p["sessionId"]})
                with self.lock:
                    self.latest = base64.b64decode(p["data"])
                self.frames_in += 1

    def close(self) -> None:
        self.stop.set()
        try:
            self.ws and self.ws.close()
        except Exception:
            pass
        self.proc.terminate()
        try:
            self.proc.wait(timeout=10)
        except Exception:
            self.proc.kill()
        shutil.rmtree(self.profile, ignore_errors=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("out")
    ap.add_argument("--rover", default="rover_1", help="HUD 에서 고를 로버 (끝나는 기준도 이 로버)")
    ap.add_argument("--rovers", nargs="+", default=["rover_1", "rover_2", "rover_3"])
    ap.add_argument("--until", choices=["rover", "all"], default="rover")
    ap.add_argument("--url", default="http://localhost:8088")
    ap.add_argument("--size", default="1920x1080")
    ap.add_argument("--fps", type=float, default=20.0)
    ap.add_argument("--quality", type=int, default=85, help="Chrome 이 넘기는 JPEG 품질")
    ap.add_argument("--timebase", choices=["sim", "wall"], default="sim")
    ap.add_argument("--tail", type=float, default=3.0)
    ap.add_argument("--max-wall", type=float, default=3 * 3600.0)
    ap.add_argument("--hide-address", action="store_true",
                    help="왼쪽 위의 접속 주소 알약을 숨기고 녹화 (공개할 영상용)")
    ap.add_argument("--stop-sim", type=float, default=0.0,
                    help="시뮬레이션 시각이 이 값(초)이 되면 MISSION_COMPLETE 를 기다리지 않고 멈춤")
    a = ap.parse_args()
    w, h = (int(v) for v in a.size.lower().split("x"))
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)

    cast = Screencast(f"{a.url.rstrip('/')}/?rover={a.rover}", w, h, a.quality, a.hide_address)
    threading.Thread(target=cast.run, daemon=True).start()
    enc = _encoder()
    ff = subprocess.Popen(
        ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "image2pipe",
         "-framerate", f"{a.fps:g}", "-c:v", "mjpeg", "-i", "-",
         "-vf", f"scale={w}:{h}:flags=lanczos,format=yuv420p", *enc,
         "-movflags", "+faststart", a.out], stdin=subprocess.PIPE)
    print(f"[record-hud] {a.rover} · {w}x{h} · {a.fps:g} fps ({a.timebase} 시각) · {enc[1]} → {a.out}",
          flush=True)

    rclpy.init()
    node = Node("record_hud")
    state = {ns: "" for ns in a.rovers}
    done_at = [None]
    clock = {"t": None}
    written = [0]
    next_t = [None]

    def tick(t: float) -> bool:
        """시각 t 까지 밀린 장을 쓴다. 끝났으면 False."""
        with cast.lock:
            jpeg = cast.latest
        if jpeg is None:
            return True
        if next_t[0] is None:
            next_t[0] = t
        while next_t[0] <= t:
            try:
                ff.stdin.write(jpeg)
            except (BrokenPipeError, ValueError):
                return False
            written[0] += 1
            next_t[0] += 1.0 / a.fps
        return not (done_at[0] is not None and t - done_at[0] >= a.tail)

    def finished() -> bool:
        if a.until == "rover":
            return state.get(a.rover) == "MISSION_COMPLETE"
        return all(s == "MISSION_COMPLETE" for s in state.values())

    def on_state(ns, msg):
        state[ns] = msg.state
        if done_at[0] is None and finished() and clock["t"] is not None:
            done_at[0] = clock["t"]
            print(f"[record-hud] {('모든 로버' if a.until == 'all' else a.rover)} MISSION_COMPLETE "
                  f"— {a.tail:g} 초 뒤 멈춤", flush=True)

    def on_odom(msg):
        clock["t"] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    node.create_subscription(Odometry, f"/{a.rover}/ground_truth/odom", on_odom,
                             qos_profile_sensor_data)
    for ns in a.rovers:
        node.create_subscription(MissionState, f"/{ns}/mission/state",
                                 lambda m, ns=ns: on_state(ns, m), 10)
    start, last_note, wall0 = time.time(), 0.0, None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if a.timebase == "wall":
                if cast.latest is not None and wall0 is None:
                    wall0 = time.time()
                t = (time.time() - wall0) if wall0 is not None else None
                if done_at[0] is None and finished() and t is not None:
                    done_at[0] = t
            else:
                t = clock["t"]
            if t is not None and not tick(t):
                break
            if a.stop_sim > 0 and clock["t"] is not None and clock["t"] >= a.stop_sim:
                print(f"[record-hud] 시뮬레이션 {a.stop_sim:g} 초 — 멈춤", flush=True)
                break
            if time.time() - start > a.max_wall:
                print("[record-hud] 시간 제한 — 여기까지 저장", flush=True)
                break
            if time.time() - last_note > 60.0:
                last_note = time.time()
                print(f"[record-hud] 받은 장 {cast.frames_in} · 쓴 장 {written[0]} "
                      f"({written[0] / a.fps:.0f} 초) · {a.rover} {state.get(a.rover) or '-'}",
                      flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        cast.close()
        try:
            ff.stdin.close()
            ff.wait(timeout=120)
        except Exception:
            pass
        size = os.path.getsize(a.out) / 1e6 if os.path.exists(a.out) else 0.0
        print(f"[record-hud] 저장: {a.out} — {written[0]} 장 = {written[0] / a.fps:.0f} 초, "
              f"{size:.0f} MB (Chrome 이 보낸 장 {cast.frames_in})", flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
