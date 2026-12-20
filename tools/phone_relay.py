"""Serve the camera page, host clock and camera-only WSS on a trusted LAN."""
import argparse
import json
from pathlib import Path
import ssl
import time

from tornado import ioloop, web, websocket

PAGE = Path(__file__).resolve().parents[1] / "web_controller/static/phone/index.html"
TOPIC = "/camera/image_raw/compressed"


class Phone(web.RequestHandler):
    def get(self):
        self.set_header("Cache-Control", "no-store")
        self.write(PAGE.read_text())


class Clock(websocket.WebSocketHandler):
    def on_message(self, message):
        self.write_message({"host": time.time_ns() / 1e6})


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
    args = parser.parse_args()
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.load_cert_chain(Path.home() / "certs/cert.pem", Path.home() / "certs/key.pem")
    app = web.Application([(r"/phone/?", Phone), (r"/clock", Clock), (r"/camera", Camera)])
    app.listen(8443, address=args.address, ssl_options=tls)
    print(f"https://{args.address}:8443/phone/", flush=True)
    ioloop.IOLoop.current().start()


if __name__ == "__main__":
    main()
