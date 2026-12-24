"""Serve the camera page, host clock and camera-only WSS on a trusted LAN."""
import argparse
import json
from pathlib import Path
import re
import ssl
import time

from tornado import ioloop, web, websocket

ROOT = Path(__file__).resolve().parents[1]
PAGE = ROOT / "web_controller/static/phone/index.html"
TOPIC = "/camera/image_raw/compressed"


def camera_page(size=None):
    page = PAGE.read_text()
    if size is None:
        return page
    w, h = size
    if not (type(w) is int and type(h) is int and 0 < h < w):
        raise ValueError("Expected landscape calibration dimensions")
    page, count = re.subn(r'(<canvas id="canvas") width="\d+" height="\d+"',
                          rf'\g<1> width="{w}" height="{h}"', page, count=1)
    if count != 1:
        raise ValueError("Phone page is missing its calibration canvas")
    return page


class Phone(web.RequestHandler):
    def get(self):
        self.set_header("Cache-Control", "no-store")
        self.write(camera_page(self.settings.get("camera_size")))


class Clock(websocket.WebSocketHandler):
    def on_message(self, message):
        if message == "time":
            self.write_message({"host": time.time_ns() / 1e6})
            return
        # Geometry notifications have no clock response. Only numeric device
        # dimensions and angles are useful. Never log the camera payload.
        if len(message) > 1024:
            return
        try:
            fields = json.loads(message)["geometry"]
            clean = {}
            for key in ("video", "callback", "track", "coded", "display",
                        "angle", "rotation", "turn", "output"):
                value = fields.get(key)
                if isinstance(value, int) or (isinstance(value, list) and len(value) == 2
                        and all(isinstance(x, int) for x in value)):
                    clean[key] = value
            print("Phone geometry", json.dumps(clean), flush=True)
        except (ValueError, TypeError, KeyError, AttributeError):
            return


class Camera(websocket.WebSocketHandler):
    upstream = None

    async def open(self):
        self.upstream = await websocket.websocket_connect(
            "ws://127.0.0.1:9090", on_message_callback=self.reply)

    def reply(self, message):
        if message is None:
            self.close()
        elif self.ws_connection:
            self.write_message(message)

    async def on_message(self, message):
        data = json.loads(message)
        if data.get("topic") != TOPIC or data.get("op") not in (
                "advertise", "unadvertise", "publish"):
            self.close(1008)
            return
        await self.upstream.write_message(message)

    def on_close(self):
        if self.upstream:
            self.upstream.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", help="Laptop Wi-Fi IPv4 address")
    parser.add_argument("--rig-yaml", type=Path,
                        help="Same calibration profile as the ROS rig_yaml argument")
    args = parser.parse_args()
    size = None
    if args.rig_yaml:
        import sys
        sys.path.insert(0, str(ROOT))
        from openvio_slam.utils.rig import load_profile
        size = load_profile(args.rig_yaml)[-1]
        camera_page(size)
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.load_cert_chain(Path.home() / "certs/cert.pem", Path.home() / "certs/key.pem")
    app = web.Application([(r"/phone/?", Phone), (r"/clock", Clock), (r"/camera", Camera)],
                          camera_size=size)
    app.listen(8443, address=args.address, ssl_options=tls)
    print(f"https://{args.address}:8443/phone/", flush=True)
    ioloop.IOLoop.current().start()


if __name__ == "__main__":
    main()
