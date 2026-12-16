"""Serve the local OpenRUA simulation cameras as live JPEG streams."""

import argparse
from contextlib import ExitStack
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from threading import Condition, Thread
from urllib.parse import urlsplit

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image


SCENES = {
    "drawer": (72, "抽屉场景", {"agentview": "主视角", "birdview": "俯视", "robot0_eye_in_hand": "腕部相机"}),
    "mobile": (73, "移动底盘", {"robot0_agentview_left": "左相机", "robot0_agentview_right": "右相机", "robot0_eye_in_hand": "腕部相机"}),
}


class Camera:
    def __init__(self, node, name):
        self.node = node
        self.topic = f"/{name}/color/image_raw"
        self.bridge = CvBridge()
        self.changed = Condition()
        self.frame = b""
        self.sequence = 0
        self.viewers = 0
        self.subscription = None

    def update(self, message):
        rgb = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        ok, jpeg = cv2.imencode(".jpg", rgb, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if ok:
            with self.changed:
                self.frame = jpeg.tobytes()
                self.sequence += 1
                self.changed.notify_all()

    def subscribe(self):
        with self.changed:
            if self.viewers == 0:
                self.frame = b""
                self.subscription = self.node.create_subscription(Image, self.topic, self.update, 1)
            self.viewers += 1

    def unsubscribe(self):
        with self.changed:
            self.viewers -= 1
            if self.viewers == 0:
                self.node.destroy_subscription(self.subscription)
                self.subscription = None

    def next_frame(self, after):
        with self.changed:
            if not self.changed.wait_for(lambda: self.frame and self.sequence != after, timeout=12):
                return None
            return self.sequence, self.frame


def handler_for(page, cameras):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = urlsplit(self.path).path
            if path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
            elif path in cameras:
                self.stream(cameras[path])
            else:
                self.send_error(404)

        def stream(self, camera):
            camera.subscribe()
            try:
                self.connection.settimeout(12)
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                sequence = -1
                while frame := camera.next_frame(sequence):
                    sequence, jpeg = frame
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii"))
                    self.wfile.write(jpeg + b"\r\n")
            except OSError:
                pass  # Browser closed the stream or switched cameras.
            finally:
                camera.unsubscribe()

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8794)
    args = parser.parse_args()

    page = Path(__file__).with_suffix(".html").read_text(encoding="utf-8")
    page = page.replace("__SCENES__", json.dumps(SCENES, ensure_ascii=False)).encode("utf-8")
    cameras = {}
    with ExitStack() as cleanup:
        for scene, (domain, _, names) in SCENES.items():
            context = Context()
            rclpy.init(args=[], context=context, domain_id=domain)
            cleanup.callback(context.try_shutdown)
            node = rclpy.create_node(f"openrua_camera_view_{scene}", context=context)
            cleanup.callback(node.destroy_node)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            cleanup.callback(executor.shutdown)
            Thread(target=executor.spin, daemon=True).start()
            cameras.update({f"/camera/{scene}/{name}": Camera(node, name) for name in names})

        with ThreadingHTTPServer(("127.0.0.1", args.port), handler_for(page, cameras)) as server:
            print(f"OpenRUA cameras http://127.0.0.1:{server.server_port}/", flush=True)
            server.serve_forever()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
