#!/usr/bin/env python3
"""Record two WAMs and an optional camera to one demonstration directory."""

import argparse
import csv
from datetime import datetime, timezone
import ipaddress
import math
import os
from pathlib import Path
from queue import Empty, Full, Queue
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
from threading import Event, Thread
import time
from uuid import uuid4

import wam_packet
from alignment import write_alignment
from joystick import RecordJoystick


FLIR_FRAME_HEADER = struct.Struct("<QII")


class FlirCapture:
    def __init__(self, device, executable):
        self.process = subprocess.Popen(
            [str(executable), device], stdout=subprocess.PIPE
        )

    def read(self):
        import numpy as np

        header = self.process.stdout.read(FLIR_FRAME_HEADER.size)
        if len(header) != FLIR_FRAME_HEADER.size:
            raise RuntimeError("Spinnaker camera stopped before delivering a frame")
        stamp, width, height = FLIR_FRAME_HEADER.unpack(header)
        size = width * height * 3
        if not 0 < size <= 128 * 1024 * 1024:
            raise RuntimeError("invalid Spinnaker frame dimensions")
        data = self.process.stdout.read(size)
        if len(data) != size:
            raise RuntimeError("incomplete Spinnaker frame")
        return stamp, np.frombuffer(data, dtype=np.uint8).reshape(height, width, 3)

    def release(self):
        self.process.stdout.close()
        self.process.terminate()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()


class Camera:
    def __init__(self, cv2, device, backend="v4l2", flir_executable=None):
        self.cv2 = cv2
        self.device = device
        self.backend = backend
        self.flir_executable = flir_executable
        self.flir_process = None
        self.frames = Queue(maxsize=16)
        self.stop = Event()
        self.error = None
        self.dropped = 0
        self.thread = Thread(target=self.run, name="camera", daemon=True)

    def run(self):
        capture = None
        try:
            if self.backend == "flir":
                capture = FlirCapture(self.device, self.flir_executable)
                self.flir_process = capture.process
            else:
                capture = self.cv2.VideoCapture(self.device, self.cv2.CAP_V4L2)
                if not capture.isOpened():
                    raise RuntimeError(f"cannot open camera {self.device}")
                capture.set(self.cv2.CAP_PROP_BUFFERSIZE, 1)
            while not self.stop.is_set():
                if self.backend == "flir":
                    stamp, frame = capture.read()
                else:
                    success, frame = capture.read()
                    stamp = time.monotonic_ns()
                    if not success:
                        raise RuntimeError(f"cannot read from camera {self.device}")
                success, jpeg = self.cv2.imencode(".jpg", frame)
                if not success:
                    raise RuntimeError("cannot encode camera frame")
                try:
                    self.frames.put_nowait((stamp, jpeg.tobytes(), frame.shape[:2]))
                except Full:
                    self.dropped += 1
        except Exception as exc:
            if not self.stop.is_set():
                self.error = exc
        finally:
            if capture is not None:
                capture.release()

    def shutdown(self):
        self.stop.set()
        if self.flir_process is not None:
            self.flir_process.terminate()
        self.thread.join(timeout=2)
        if self.thread.is_alive() and self.flir_process is not None:
            self.flir_process.kill()
            self.thread.join(timeout=1)


def timing(stamps):
    return {
        "samples": len(stamps),
        "first_t_ns": stamps[0] if stamps else None,
        "last_t_ns": stamps[-1] if stamps else None,
        "max_gap_ns": max((b - a for a, b in zip(stamps, stamps[1:])), default=None),
    }


class Episode:
    def __init__(self, args, camera):
        self.started_utc = datetime.now(timezone.utc)
        self.name = self.started_utc.strftime("episode_%Y%m%dT%H%M%S_") + uuid4().hex[:8]
        self.path = args.output / (self.name + ".partial")
        self.path.mkdir(parents=True)
        self.camera_enabled = camera is not None
        if self.camera_enabled:
            (self.path / "images").mkdir()
        self.file = (self.path / "state.csv").open("w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(("t_ns", *wam_packet.COLUMNS))
        self.frame_file = (self.path / "frames.csv").open("w", newline="")
        self.frame_writer = csv.writer(self.frame_file)
        self.frame_writer.writerow(("t_ns", "image", "height", "width"))
        self.start_ns = time.monotonic_ns()
        self.state_times = []
        self.frame_times = []
        self.camera_drops_at_start = camera.dropped if self.camera_enabled else 0
        self.rejected_packets = 0

    def state(self, stamp, values):
        t_ns = stamp - self.start_ns
        self.writer.writerow((t_ns, *values))
        self.state_times.append(t_ns)

    def frame(self, stamp, jpeg, shape):
        if stamp < self.start_ns:
            return
        t_ns = stamp - self.start_ns
        path = f"images/{len(self.frame_times):06d}.jpg"
        (self.path / path).write_bytes(jpeg)
        self.frame_writer.writerow((t_ns, path, *shape))
        self.frame_times.append(t_ns)

    def save(self, args, sender, camera, stop_ns):
        if len(self.state_times) < 2:
            raise ValueError("capture at least two state packets")
        if self.camera_enabled and len(self.frame_times) < 2:
            raise ValueError("capture at least two camera frames")
        metadata = {
            "task": args.task,
            "started_utc": self.started_utc.isoformat(),
            "duration_ns": stop_ns - self.start_ns,
            "clock": "collector monotonic, relative to episode start",
            "state": {
                **timing(self.state_times),
                "sender_ip": sender[0],
                "sender_port": sender[1],
                "bind": args.bind,
                "port": args.port,
                "rejected_packets": self.rejected_packets,
            },
            "camera": {
                **timing(self.frame_times),
                "enabled": self.camera_enabled,
                "device": args.camera if self.camera_enabled else None,
                "backend": getattr(args, "camera_backend", "v4l2") if self.camera_enabled else None,
                "queue_drops_observed": camera.dropped - self.camera_drops_at_start if self.camera_enabled else 0,
                "match_limit_ns": round(args.max_skew_ms * 1e6),
            },
        }
        matched = write_alignment(self.path, self.frame_times, self.state_times, metadata)
        self.close()
        destination = self.path.with_name(self.name)
        self.path.rename(destination)
        summary = f"Saved {destination} with {len(self.state_times)} state samples"
        if self.camera_enabled:
            summary += f", {len(self.frame_times)} images, {matched} matched"
        print(summary, flush=True)

    def close(self):
        self.file.close()
        self.frame_file.close()

    def discard(self):
        self.close()
        shutil.rmtree(self.path)


def collect(args, udp, camera, stop, joystick=None):
    episode = None
    state_stamp = frame_stamp = 0
    sender = None
    streams = "telemetry"
    if camera is not None:
        camera.thread.start()
        streams += " and camera"
    print(f"Waiting for {streams}. r + Enter to record, s to save, d to discard, q to quit.", flush=True)
    pending = bytearray()
    stdin = sys.stdin
    try:
        while not stop.is_set():
            if camera is not None:
                if camera.error is not None:
                    raise RuntimeError(f"camera capture failed: {camera.error}")

                for _ in range(camera.frames.maxsize):
                    try:
                        frame = camera.frames.get_nowait()
                    except Empty:
                        break
                    frame_stamp = frame[0]
                    if episode is not None:
                        episode.frame(*frame)

            readers = [udp]
            if stdin is not None:
                readers.append(stdin)
            joystick_fd = joystick.connect() if joystick is not None else None
            if joystick_fd is not None:
                readers.append(joystick_fd)
            ready, _, _ = select.select(readers, [], [], 0.01)
            if udp in ready:
                datagram, address = udp.recvfrom(wam_packet.PACKET.size + 1)
                stamp = time.monotonic_ns()
                permitted_ip = args.sender is None or address[0] == args.sender
                if permitted_ip and (sender is None or address == sender):
                    try:
                        values = wam_packet.decode(datagram)
                    except ValueError:
                        if episode is not None:
                            episode.rejected_packets += 1
                    else:
                        if sender is None:
                            sender = address
                            print(f"Receiving state packets from {sender[0]}:{sender[1]}.", flush=True)
                        state_stamp = stamp
                        if episode is not None:
                            episode.state(stamp, values)

            commands = []
            if joystick_fd in ready:
                commands.extend([b"toggle"] * joystick.read_presses())
            if stdin in ready:
                chunk = os.read(stdin.fileno(), 4096)
                if not chunk:
                    if joystick is None:
                        return
                    stdin = None
                pending.extend(chunk)
                while b"\n" in pending:
                    line, _, pending = pending.partition(b"\n")
                    commands.append(line.strip().lower())

            for command in commands:
                if command == b"toggle":
                    command = b"r" if episode is None else b"s"
                if command == b"q":
                    return
                if command == b"r" and episode is None:
                    now = time.monotonic_ns()
                    if not state_stamp or now - state_stamp > 1_000_000_000:
                        print("Waiting for a valid WAM state packet.", flush=True)
                    elif camera is not None and (not frame_stamp or now - frame_stamp > 1_000_000_000):
                        print("Waiting for a camera frame.", flush=True)
                    else:
                        episode = Episode(args, camera)
                        print(f"Recording {episode.name}.", flush=True)
                elif command == b"s" and episode is not None:
                    try:
                        episode.save(args, sender, camera, time.monotonic_ns())
                    except ValueError as exc:
                        print(f"Still recording. Cannot save yet: {exc}.", flush=True)
                    else:
                        episode = None
                elif command == b"d" and episode is not None:
                    episode.discard()
                    episode = None
                    print("Discarded the active episode.", flush=True)
                elif command:
                    print("Use r to start, s to save, d to discard, or q to quit.", flush=True)
    finally:
        if joystick is not None:
            joystick.close()
        if camera is not None:
            camera.shutdown()
        if episode is not None:
            episode.close()
            print(f"Unfinished capture retained at {episode.path}", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", required=True, help="task label stored with each demonstration")
    parser.add_argument("--output", type=Path, default=Path("episodes"), help="episode directory")
    parser.add_argument("--no-camera", action="store_true", help="record robot state without opening a camera")
    parser.add_argument("--camera-backend", choices=("v4l2", "flir"), default="v4l2")
    parser.add_argument("--camera", help="V4L2 device path, or FLIR serial number (default: auto for FLIR)")
    parser.add_argument("--flir-executable", type=Path,
                        default=Path(__file__).resolve().parents[1] / "build" / "flir_capture",
                        help="path to the Spinnaker capture executable")
    parser.add_argument("--bind", type=ipaddress.IPv4Address, default="127.0.0.1", help="local IPv4 address")
    parser.add_argument("--port", type=int, default=6554, help="network.telemetry_port in teleop_config.yaml")
    parser.add_argument("--sender", type=ipaddress.IPv4Address, help="expected telemetry sender IPv4 address")
    parser.add_argument("--joystick", help="local Linux joystick device, such as /dev/input/js0")
    parser.add_argument("--record-button", type=int, help="joystick button number; omit to learn from a press")
    parser.add_argument("--max-skew-ms", type=float, default=20.0,
                        help="maximum age of a state sample matched to a camera frame")
    args = parser.parse_args()
    if not args.no_camera and args.camera is None:
        args.camera = "auto" if args.camera_backend == "flir" else "/dev/video0"
    if not args.no_camera and args.camera_backend == "flir":
        args.flir_executable = args.flir_executable.resolve()
        if not os.access(args.flir_executable, os.X_OK):
            parser.error(f"build flir_capture with the Spinnaker SDK or set --flir-executable ({args.flir_executable})")
    if not args.task.strip():
        parser.error("--task needs a nonempty label")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if not math.isfinite(args.max_skew_ms) or args.max_skew_ms <= 0:
        parser.error("--max-skew-ms must be finite and positive")
    if args.record_button is not None and (not args.joystick or not 0 <= args.record_button <= 255):
        parser.error("--record-button requires --joystick and a number from 0 to 255")
    args.bind = str(args.bind)
    args.sender = str(args.sender) if args.sender is not None else None

    stop = Event()

    def request_stop(_signum, _frame):
        stop.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    camera = None
    if not args.no_camera:
        try:
            import cv2
        except ImportError:
            parser.exit(1, "OpenCV is required for camera recording. Install python3-opencv or opencv-python-headless.\n")
        camera = Camera(cv2, args.camera, args.camera_backend, args.flir_executable)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            udp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024)
            udp.bind((args.bind, args.port))
            joystick = RecordJoystick(args.joystick, args.record_button) if args.joystick else None
            collect(args, udp, camera, stop, joystick)
    except (OSError, RuntimeError) as exc:
        parser.exit(1, f"Recording failed: {exc}\n")


if __name__ == "__main__":
    main()
