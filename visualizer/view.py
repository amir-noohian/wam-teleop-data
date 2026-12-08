#!/usr/bin/env python3
"""Serve a saved WAM episode in a local browser."""

import argparse
import csv
from functools import lru_cache, partial
import gzip
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import re
import sys


HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from recorder.alignment import frame_matches


def number(value):
    if value is None or value == "":
        return None
    result = float(value)
    return result if math.isfinite(result) else None


class Episode:
    def __init__(self, directory):
        self.directory = directory
        metadata = json.loads((directory / "metadata.json").read_text())
        columns = [
            f"{arm}_{group}_{joint}"
            for group in ("jp", "jv")
            for arm in ("leader", "follower")
            for joint in range(1, 8)
        ]
        columns += ["gripper_command", "gripper_pos", "gripper_feedback_valid", "gripper_fault"]
        state = {column: [] for column in columns}
        state_time = []
        with (directory / "state.csv").open(newline="") as source:
            for row in csv.DictReader(source):
                state_time.append(int(row["t_ns"]))
                for column in columns:
                    state[column].append(number(row.get(column)))

        frame_time = []
        self.images = []
        with (directory / "frames.csv").open(newline="") as source:
            for row in csv.DictReader(source):
                frame_time.append(int(row["t_ns"]))
                image = (directory / row["image"]).resolve()
                image.relative_to(directory)
                self.images.append(image)
        if not state_time:
            raise ValueError("episode needs at least one state sample")
        if not frame_time and metadata["camera"].get("enabled", True):
            raise ValueError("camera episode needs at least one frame")

        matches = [
            None if index is None else [index, -offset / 1e6]
            for index, offset in frame_matches(frame_time, state_time, metadata["camera"]["match_limit_ns"])
        ]
        last_frame_time = frame_time[-1] if frame_time else 0

        self.payload = json.dumps({
            "name": directory.name,
            "task": metadata.get("task", directory.name),
            "duration": max(metadata.get("duration_ns", 0), last_frame_time, state_time[-1]) / 1e9,
            "stateTime": [stamp / 1e9 for stamp in state_time],
            "frameTime": [stamp / 1e9 for stamp in frame_time],
            "state": state,
            "matches": matches,
            "maxSkew": max((match[1] for match in matches if match is not None), default=None),
            "matchedCount": sum(match is not None for match in matches),
        }, separators=(",", ":"), allow_nan=False).encode()
        self.compressed = gzip.compress(self.payload, compresslevel=4)

    @lru_cache(maxsize=48)
    def preview(self, index):
        import cv2

        image = cv2.imread(str(self.images[index]))
        if image is None:
            raise ValueError("cannot read frame")
        height, width = image.shape[:2]
        if width > 960:
            image = cv2.resize(image, (960, round(height * 960 / width)), interpolation=cv2.INTER_AREA)
        success, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not success:
            raise ValueError("cannot encode frame")
        return jpeg.tobytes()


class ViewerHandler(BaseHTTPRequestHandler):
    def __init__(self, *args, episode, **kwargs):
        self.episode = episode
        super().__init__(*args, **kwargs)

    def do_GET(self):
        if self.path == "/":
            self.reply("text/html; charset=utf-8", (HERE / "index.html").read_bytes())
        elif self.path == "/viewer.js":
            self.reply("text/javascript; charset=utf-8", (HERE / "viewer.js").read_bytes())
        elif self.path == "/episode.json":
            accepts_gzip = "gzip" in self.headers.get("Accept-Encoding", "")
            if accepts_gzip:
                self.reply("application/json", self.episode.compressed, encoding="gzip")
            else:
                self.reply("application/json", self.episode.payload)
        else:
            frame = re.fullmatch(r"/frame/(\d{1,10})\.jpg", self.path)
            if not frame:
                self.send_error(404)
                return
            try:
                image = self.episode.preview(int(frame[1]))
            except (IndexError, ValueError):
                self.send_error(404, "Frame unavailable")
                return
            self.reply("image/jpeg", image)

    def reply(self, media_type, content, encoding=None):
        try:
            self.send_response(200)
            self.send_header("Content-Type", media_type)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            if encoding:
                self.send_header("Content-Encoding", encoding)
            self.end_headers()
            self.wfile.write(content)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_request(self, code="-", size="-"):
        if code != 200:
            super().log_request(code, size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", nargs="?", type=Path, help="saved episode directory (default: latest saved episode)")
    parser.add_argument("--port", type=int, default=8766)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")

    if args.episode is None:
        candidates = [
            path for path in (HERE.parent / "episodes").glob("episode_*")
            if not path.name.endswith(".partial") and (path / "metadata.json").is_file()
        ]
        if not candidates:
            parser.error("no saved episodes in episodes/")
        args.episode = max(candidates, key=lambda path: path.name)

    try:
        episode = Episode(args.episode.resolve())
        if episode.images:
            import cv2  # Verify the frame-preview dependency before starting the server.

        handler = partial(ViewerHandler, episode=episode)
        with ThreadingHTTPServer(("127.0.0.1", args.port), handler) as server:
            print(f"Viewing {episode.directory.name} at http://127.0.0.1:{args.port}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    except ImportError:
        parser.exit(1, "OpenCV is required. Use the same Python environment as the recorder.\n")
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f"Could not open the episode viewer: {error}\n")


if __name__ == "__main__":
    main()
