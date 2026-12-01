"""HUD 카메라 영상 — ROS 영상 토픽을 MJPEG 로 (mission_web_node 의 /stream).

예전에는 web_video_server 가 영상을 JPEG 로 만들고 HUD 서버가 그것을 다시 중계했다.
web_video_server 3.1.0 은 같은 영상에 짧은 연결을 빠르게 열고 닫으면(HUD 를 열거나
로버를 바꿀 때) 스레드 하나가 CPU 100 % 로 도는 채 멈춰, 그 뒤로 어떤 영상도 내보내지
않았다 (2026-12-01). 그래서 직접 만든다 — 이 파일이 그 영상 서버(hud_video_node)다.

HUD 서버(mission_web_node)와 같은 프로세스에 두면 영상 수신·인코딩과 상태 전송이 파이썬
GIL 을 두고 다퉈, 시뮬레이터가 13 Hz 로 내보내는 추적 카메라가 브라우저에는 4-5 장만
닿았다. 그래서 따로 프로세스로 띄우고 (127.0.0.1:WEB_VIDEO_PORT, 밖에 열지 않음), HUD 서버가
/stream 으로 그대로 중계한다 (포트 하나로 모으기).

  · 영상마다 구독은 하나, JPEG 인코딩도 장마다 한 번 — 보는 브라우저가 몇이든 같다.
  · 보는 브라우저가 있을 때만 구독한다. 마지막 브라우저가 떠나고 linger_sec 뒤 구독을
    푼다 (로버를 바꾸거나 다시 연결할 때 구독을 붙였다 뗐다 하지 않게). 시뮬레이터의
    camera gate 는 구독자가 없는 카메라를 그리지 않으므로, 이 구독이 곧 "그려라" 신호다.
  · 구독·해제는 영상 전용 노드의 실행기 스레드에서만 한다 (타이머로 맞춘다).
"""
from __future__ import annotations

import os
import re
import threading
import time
from typing import Dict, Optional

import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

try:
    import cv2
except ImportError:                      # pragma: no cover
    cv2 = None

VIDEO_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE,
                       history=HistoryPolicy.KEEP_LAST, depth=1)
BOUNDARY = "frame"


class _Feed:
    def __init__(self) -> None:
        self.cond = threading.Condition()
        self.jpeg: Optional[bytes] = None
        self.seq = 0
        self.clients = 0
        self.idle_since = time.monotonic()
        self.sub = None
        self.last_enc = 0.0
        self.frames = 0
        self.enc_sec = 0.0


class VideoHub:
    def __init__(self, node: Node, quality: int = 80, max_fps: float = 15.0,
                 linger_sec: float = 2.0) -> None:
        self.node = node
        self.quality = int(quality)
        self.min_gap = 1.0 / max(1.0, float(max_fps))
        self.linger = float(linger_sec)
        self._feeds: Dict[str, _Feed] = {}
        self._lock = threading.Lock()
        node.create_timer(0.25, self._reconcile)
        node.create_timer(30.0, self._log_stats)

    def _log_stats(self) -> None:
        with self._lock:
            busy = any(f.clients for f in self._feeds.values())
        if busy:
            self.node.get_logger().info(f"영상: {self.stats()}")

    # ── 브라우저 쪽 (Flask 스레드) ──────────────────────────────────
    def open(self, topic: str) -> _Feed:
        with self._lock:
            f = self._feeds.setdefault(topic, _Feed())
            f.clients += 1
            return f

    def close(self, topic: str) -> None:
        with self._lock:
            f = self._feeds.get(topic)
            if f is not None:
                f.clients = max(0, f.clients - 1)
                if f.clients == 0:
                    f.idle_since = time.monotonic()

    def frames(self, topic: str, give_up_sec: float = 15.0, resend_sec: float = 1.0):
        """MJPEG 조각을 낸다. 새 장이 없으면 resend_sec 마다 마지막 장을 다시 보낸다 —
        브라우저가 떠난 것을 알아차리려면 무언가를 써 봐야 하기 때문이다. 처음부터
        give_up_sec 동안 한 장도 없으면 (그런 토픽이 없음) 끝낸다."""
        f = self.open(topic)
        try:
            seen, start = -1, time.monotonic()
            while True:
                with f.cond:
                    f.cond.wait_for(lambda: f.seq != seen, timeout=resend_sec)
                    jpeg, seq = f.jpeg, f.seq
                if jpeg is None:
                    if time.monotonic() - start > give_up_sec:
                        return
                    continue
                seen = seq
                yield (b"--" + BOUNDARY.encode() + b"\r\nContent-Type: image/jpeg\r\n"
                       b"Content-Length: " + str(len(jpeg)).encode() + b"\r\n\r\n"
                       + jpeg + b"\r\n")
        finally:
            self.close(topic)

    # ── ROS 쪽 (영상 노드의 실행기 스레드) ─────────────────────────────
    def _reconcile(self) -> None:
        now = time.monotonic()
        with self._lock:
            items = list(self._feeds.items())
        for topic, f in items:
            if f.clients > 0 and f.sub is None:
                f.sub = self.node.create_subscription(
                    Image, topic, lambda m, f=f: self._on_image(f, m), VIDEO_QOS)
            elif f.clients == 0 and f.sub is not None and now - f.idle_since > self.linger:
                self.node.destroy_subscription(f.sub)
                f.sub = None
                with f.cond:
                    f.jpeg = None        # 다시 볼 때 오래된 장을 먼저 보여 주지 않게
            if f.clients == 0 and f.sub is None:
                with self._lock:
                    if f.clients == 0 and self._feeds.get(topic) is f:
                        del self._feeds[topic]

    def _on_image(self, f: _Feed, msg: Image) -> None:
        now = time.monotonic()
        if f.clients == 0 or now - f.last_enc < self.min_gap or cv2 is None:
            return
        t0 = time.perf_counter()
        jpeg = self._encode(msg)
        if jpeg is None:
            return
        f.enc_sec += time.perf_counter() - t0
        f.frames += 1
        f.last_enc = now
        with f.cond:
            f.jpeg = jpeg
            f.seq += 1
            f.cond.notify_all()

    def _encode(self, msg: Image) -> Optional[bytes]:
        enc = msg.encoding.lower()
        h, w = int(msg.height), int(msg.width)
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        try:
            if enc in ("rgb8", "bgr8"):
                img = buf.reshape(h, int(msg.step))[:, :w * 3].reshape(h, w, 3)
                if enc == "rgb8":
                    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            elif enc in ("rgba8", "bgra8"):
                img = buf.reshape(h, int(msg.step))[:, :w * 4].reshape(h, w, 4)
                img = cv2.cvtColor(img, cv2.COLOR_RGBA2BGR if enc == "rgba8"
                                   else cv2.COLOR_BGRA2BGR)
            elif enc in ("mono8", "8uc1"):
                img = buf.reshape(h, int(msg.step))[:, :w]
            else:
                return None
            ok, out = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            return out.tobytes() if ok else None
        except Exception:
            return None

    def stats(self) -> str:
        with self._lock:
            items = list(self._feeds.items())
        return ", ".join(f"{t} 보는 곳 {f.clients} · {f.frames}장 "
                         f"(인코딩 평균 {1e3 * f.enc_sec / max(1, f.frames):.1f} ms)"
                         for t, f in items) or "없음"


def main(args=None) -> None:
    """hud_video_node — 127.0.0.1:WEB_VIDEO_PORT 의 GET /stream?topic=… 에 MJPEG 를 낸다."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from urllib.parse import parse_qs, urlparse

    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    rclpy.init(args=args)
    node = Node("hud_video_node")
    hub = VideoHub(node,
                   quality=int(os.environ.get("WEB_JPEG_QUALITY", "80")),
                   max_fps=float(os.environ.get("WEB_VIDEO_MAX_FPS", "30")))
    ex = SingleThreadedExecutor()
    ex.add_node(node)

    def _spin():
        try:
            ex.spin()
        except Exception:                 # 종료할 때 (ExternalShutdownException 등)
            pass

    threading.Thread(target=_spin, daemon=True).start()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.0"

        def do_GET(self):                                     # noqa: N802
            u = urlparse(self.path)
            topic = (parse_qs(u.query).get("topic") or [""])[0]
            if u.path != "/stream" or not re.fullmatch(r"/[A-Za-z0-9_/]{1,120}", topic):
                self.send_error(400)
                return
            # 머리는 바로 보낸다 — 첫 장이 늦어도 중계하는 쪽이 기다리다 포기하지 않게.
            self.send_response(200)
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                for part in hub.frames(topic):
                    self.wfile.write(part)
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def log_message(self, *a):                            # 요청마다 로그를 남기지 않는다
            pass

    port = int(os.environ.get("WEB_VIDEO_PORT", "8090"))
    srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    srv.daemon_threads = True
    node.get_logger().info(f"HUD 영상 서버: http://127.0.0.1:{port}/stream?topic=… "
                           f"(JPEG 품질 {hub.quality})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
        node.destroy_node()
        rclpy.try_shutdown()
