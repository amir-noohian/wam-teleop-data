"""7-DOF state telemetry using the upstream layout on little-endian hosts."""

import math
import struct

JOINT_GROUPS = (
    "follower_jp",
    "follower_jv",
    "follower_dyngravcomp_torque",
    "environment_torque",
    "filtered_environment_torque",
    "leader_jp",
    "leader_jv",
    "leader_dyngravcomp_torque",
    "human_torque",
    "filtered_human_torque",
    "policy_jp",
    "policy_jt",
    "policy_torque_scale",
    "res_policy_jp",
    "res_policy_jt",
    "ref_policy_torque",
    "ref_torque_policy_jt",
)

STATE_COLUMNS = (
    tuple(f"{group}_{joint}" for group in JOINT_GROUPS for joint in range(1, 8))
    + tuple(
        f"{role}_{signal}_{axis}"
        for role in ("follower", "leader")
        for signal, axes in (("cart_pos", "xyz"), ("quat", "wxyz"))
        for axis in axes
    )
    + ("gripper_pos", "gripper_vel", "gripper_torque")
)
PACKET = struct.Struct(f"<{len(STATE_COLUMNS)}d2Q")
GRIPPER_COLUMNS = ("gripper_command", "gripper_feedback_valid", "gripper_current_a",
                   "gripper_object_status", "gripper_fault")
COLUMNS = STATE_COLUMNS + ("time_to_chunk_end_ns", "res_time_to_chunk_end_ns") + GRIPPER_COLUMNS
GRIPPER_OFFSET = len(JOINT_GROUPS) * 7 - 6
GRIPPER_TAG = 0x524F424F


def decode(datagram):
    if len(datagram) != PACKET.size:
        raise ValueError(f"expected {PACKET.size} bytes, received {len(datagram)}")
    values = PACKET.unpack(datagram)
    if not all(map(math.isfinite, values[:len(STATE_COLUMNS)])):
        raise ValueError("state packet contains a non-finite value")
    offset = GRIPPER_OFFSET
    if values[offset] != GRIPPER_TAG:
        return values + (None,) * len(GRIPPER_COLUMNS)
    _, command, valid, current_a, object_status, fault = values[offset:offset + 6]
    fields = (
        int(command), int(valid == 1),
        current_a if valid and current_a >= 0 else None,
        int(object_status) if valid and object_status >= 0 else None,
        int(fault) if valid and fault >= 0 else None,
    )
    return values[:offset] + (0.0,) * 6 + values[offset + 6:] + fields
