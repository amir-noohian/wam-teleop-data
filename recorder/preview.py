#!/usr/bin/env python3
"""Show the FLIR camera in a local browser."""

import argparse
from http.server import BaseHTTPRequestHandler, HTTPServer
import os
from pathlib import Path
import sys

import cv2

from record import FlirCapture


class PreviewHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != "/":
            self.send_error(404)
            return

        self.connection.settimeout(5)
        capture = None
        streaming = False
        try:
            capture = FlirCapture(self.server.camera, self.server.executable)
            while True:
                _, frame = capture.read()
                encoded, jpeg = cv2.imencode(".jpg", frame)
                if not encoded:
                    raise RuntimeError("could not encode the camera frame")
                if not streaming:
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    streaming = True

                headers = f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {jpeg.nbytes}\r\n\r\n"
                self.wfile.write(headers.encode("ascii"))
                self.wfile.write(jpeg.tobytes())
                self.wfile.write(b"\r\n")
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
        except (OSError, RuntimeError, cv2.error) as error:
            if streaming:
                print(f"FLIR preview: {error}", file=sys.stderr)
            else:
                self.send_error(503, "FLIR capture unavailable", str(error))
        finally:
            if capture is not None:
                capture.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="auto", help="FLIR camera serial number (default: auto)")
    parser.add_argument("--port", type=int, default=8765, help="local HTTP port (default: 8765)")
    args = parser.parse_args()
    executable = Path(__file__).resolve().parents[1] / "build" / "flir_capture"
    if not os.access(executable, os.X_OK):
        parser.error("build flir_capture with the Spinnaker SDK first")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")

    try:
        with HTTPServer(("127.0.0.1", args.port), PreviewHandler) as server:
            server.camera = args.camera
            server.executable = executable
            print(f"FLIR preview at http://127.0.0.1:{server.server_port}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    except OSError as error:
        parser.exit(1, f"FLIR preview: {error}\n")


if __name__ == "__main__":
    main()
