"""Run a trained DMP online on the follower computer."""

import argparse
from pathlib import Path
import socket
import struct
import time

import numpy as np

from recorder import wam_packet
from .dmp import DMP, DOF, Rollout


LOOPBACK = "127.0.0.1"
COMMAND = struct.Struct(f"<QQ{DOF}d")
STATE_TIMEOUT_NS = 100_000_000


def run(model, state_port, command_port, rate, speed, start_tolerance):
    interval_ns = round(1e9 / rate)
    latest_stamp = command_stamp = 0
    session = 0
    rollout = None
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind((LOOPBACK, state_port))
        udp.settimeout(STATE_TIMEOUT_NS * 1e-9)
        destination = (LOOPBACK, command_port)
        print(f"Waiting on UDP {state_port}. On the follower, use g to move to the start pose and p to run the DMP.",
              flush=True)
        while True:
            try:
                packet = udp.recv(wam_packet.PACKET.size + 1)
            except socket.timeout:
                if rollout is not None:
                    print("Follower telemetry timed out. Arm a new run to continue.", flush=True)
                    rollout = None
                continue
            try:
                state = wam_packet.decode(packet)
            except ValueError:
                continue
            time_offset = len(wam_packet.STATE_COLUMNS)
            stamp, armed_session = state[time_offset:time_offset + 2]
            age = time.monotonic_ns() - stamp
            if stamp <= latest_stamp or not 0 <= age < STATE_TIMEOUT_NS:
                continue
            latest_stamp = stamp
            if armed_session != session:
                if session:
                    print("Follower policy disarmed.", flush=True)
                session, rollout = armed_session, None
                if session:
                    q = np.array(state[:DOF])
                    dq = np.array(state[DOF:2 * DOF])
                    error = np.max(np.abs(q - model.start))
                    if error > start_tolerance or np.max(np.abs(dq)) > 0.05:
                        print(f"Start rejected: joint error {error:.3f} rad or arm still moving. "
                              "Use g on the follower to move to the recorded start, then re-arm.", flush=True)
                        continue
                    # Begin from measured position, with a stationary DMP after the start check.
                    rollout = Rollout(model, q, np.zeros(DOF), model.duration / speed)
                    command_stamp = stamp
                    udp.sendto(COMMAND.pack(session, stamp, *q), destination)
                    print(f"Running DMP at {speed:g}x demonstration speed.", flush=True)
                continue
            if not session:
                if stamp - command_stamp >= interval_ns:
                    udp.sendto(COMMAND.pack(0, stamp, *model.start), destination)
                    command_stamp = stamp
                continue
            if rollout is None or stamp - command_stamp < interval_ns:
                continue
            elapsed_ns = stamp - command_stamp
            if elapsed_ns >= STATE_TIMEOUT_NS:
                print("Follower telemetry gap. Arm a new run to continue.", flush=True)
                rollout = None
                continue
            finished = rollout.finished
            desired = rollout.step(elapsed_ns * 1e-9)
            udp.sendto(COMMAND.pack(session, stamp, *desired), destination)
            command_stamp = stamp
            if rollout.finished and not finished:
                print("DMP complete. Holding the final target until disarmed.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("--state-port", type=int, default=6556)
    parser.add_argument("--command-port", type=int, default=6555)
    parser.add_argument("--rate", type=float, default=100, help="maximum command rate in Hz")
    parser.add_argument("--speed", type=float, default=0.25, help="speed relative to the demonstration")
    parser.add_argument("--start-tolerance", type=float, default=0.08, help="per-joint start tolerance in radians")
    args = parser.parse_args()
    if (not 1 <= args.state_port <= 65535 or not 1 <= args.command_port <= 65535
            or args.state_port == args.command_port or not 20 <= args.rate <= 500
            or not 0 < args.speed <= 1 or not np.isfinite(args.start_tolerance) or args.start_tolerance <= 0):
        parser.error("expected distinct UDP ports, rate in [20, 500] Hz, speed in (0, 1], and positive start tolerance")
    try:
        model = DMP.load(args.model)
        run(model, args.state_port, args.command_port, args.rate, args.speed, args.start_tolerance)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(1, f"Policy failed: {exc}\n")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
