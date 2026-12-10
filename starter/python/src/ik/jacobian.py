"""ik/jacobian.py — The chain from the root to an end-effector link, forward
kinematics along that chain, and the manipulator Jacobian
(spec/IK_API.md, "/ik/robot_jacobian").

Pipeline for one request:
  1. `ChainIndex.chain_to(link)`   root -> link path of joints (all types).
  2. `chain_fk(chain, positions)`  walk the path, recording each MOVABLE
     joint's frame *after its <origin>, before its motion* (`T_i`), and the
     end-effector link's pose `T_e`.
  3. `jacobian(fk)`                one row per movable joint, via
     `jacobian_row(joint, T_i, p_e)`.

All matrices are row-major 4x4 `Mat4`s in the ROOT-LINK frame.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Sequence

from fk.transforms import (
    QUAT_IDENTITY, Mat3, Mat4, Vec3, axis_normalize, cross, mat4_from_translation_quat,
    mat4_identity, mat4_multiply, quat_from_axis_angle, quat_from_rpy, scale,
)
from fk.urdf import Joint, RobotModel


class UnknownLinkError(KeyError):
    """The requested end-effector link is not a link of the robot."""


class MalformedTreeError(ValueError):
    """The path to a link never reaches the root (a cycle). UNSPECIFIED by
    the spec, but it MUST NOT hang, so we detect it and reject."""


# ---------------------------------------------------------------------------
# Small matrix helpers (no numpy in the course image)
# ---------------------------------------------------------------------------


def sub(a: Sequence[float], b: Sequence[float]) -> List[float]:
    return [x - y for x, y in zip(a, b)]


def rotation_of(T: Mat4) -> Mat3:
    """Upper-left 3x3 of a homogeneous transform."""
    return [row[:3] for row in T[:3]]


def translation_of(T: Mat4) -> Vec3:
    """The origin of the frame `T` describes: its last column."""
    return (T[0][3], T[1][3], T[2][3])


def mat3_vec(R: Mat3, v: Sequence[float]) -> List[float]:
    return [R[r][0] * v[0] + R[r][1] * v[1] + R[r][2] * v[2] for r in range(3)]


# ---------------------------------------------------------------------------
# 1. The chain
# ---------------------------------------------------------------------------


class ChainIndex:
    """Built once per loaded robot: child link -> the joint that produces it,
    so a chain is a walk *up* from the end effector to the root."""

    def __init__(self, robot: RobotModel) -> None:
        self.robot = robot
        self._parent_joint: Dict[str, Joint] = {}
        for joint in robot.joints:
            # A link that is the child of two joints is UNSPECIFIED; keep the first.
            self._parent_joint.setdefault(joint.child, joint)

    def chain_to(self, link: str) -> List[Joint]:
        """Every joint (fixed included) from the root down to `link`, root first."""
        if link not in self.robot.links:
            raise UnknownLinkError(link)
        chain: List[Joint] = []
        current = link
        while current != self.robot.root:
            joint = self._parent_joint.get(current)
            if joint is None or len(chain) > len(self.robot.joints):
                raise MalformedTreeError(f"link {link!r} does not connect to root {self.robot.root!r}")
            chain.append(joint)
            current = joint.parent
        chain.reverse()
        return chain


# ---------------------------------------------------------------------------
# 2. Forward kinematics along the chain
# ---------------------------------------------------------------------------


def origin_matrix(joint: Joint) -> Mat4:
    """`T_origin = Trans(xyz) · Rot(rpy)`."""
    return mat4_from_translation_quat(joint.origin.xyz, quat_from_rpy(*joint.origin.rpy))


def motion_matrix(joint: Joint, q: float) -> Mat4:
    """`T_motion(q)`, in the joint frame (spec/ROBOT_DESCRIPTION.md, "Kinematic semantics")."""
    if joint.type in ("revolute", "continuous"):
        return mat4_from_translation_quat((0.0, 0.0, 0.0), quat_from_axis_angle(joint.axis, q))
    if joint.type == "prismatic":
        t = scale(list(joint.axis), q)  # axis AS WRITTEN, not normalized
        return mat4_from_translation_quat((t[0], t[1], t[2]), QUAT_IDENTITY)
    return mat4_identity()


@dataclass
class ChainFK:
    joints: List[Joint]   # the chain's MOVABLE joints, root first
    frames: List[Mat4]    # frames[i] = T_root_jointframe of joints[i], after origin, before motion
    T_e: Mat4             # the end-effector link's pose in the root frame

    @property
    def p_e(self) -> Vec3:
        return translation_of(self.T_e)


def chain_fk(chain: List[Joint], positions: Dict[str, float]) -> ChainFK:
    """Walk `chain` from the root. A movable joint missing from `positions`
    is at 0. Positions are used exactly as given (never clamped)."""
    T = mat4_identity()
    movable: List[Joint] = []
    frames: List[Mat4] = []
    for joint in chain:
        T = mat4_multiply(T, origin_matrix(joint))  # now at the joint frame, before motion
        if joint.movable:
            movable.append(joint)
            frames.append(T)
            T = mat4_multiply(T, motion_matrix(joint, positions.get(joint.name, 0.0)))
    return ChainFK(joints=movable, frames=frames, T_e=T)


# ---------------------------------------------------------------------------
# 3. The Jacobian
# ---------------------------------------------------------------------------


def jacobian_row(joint: Joint, T_i: Mat4, p_e: Vec3) -> List[float]:
    """One joint's row `[v_x, v_y, v_z, w_x, w_y, w_z]` in the root frame.

    - revolute, continuous: `[z × (p_e − p_i) ; z]` with `z = R_i · a / ‖a‖`
    - prismatic:            `[R_i · a ; 0, 0, 0]` with `a` AS WRITTEN

    `T_i` is the joint's frame after its origin, before its motion, so
    `p_i = translation_of(T_i)` and `R_i = rotation_of(T_i)`. `joint.axis`
    is the axis as written in the URDF, in the joint's own frame.
    """
    p_i = [T_i[0][-1], T_i[1][-1], T_i[2][-1]]
    R_i = [
        [T_i[0][0], T_i[0][1], T_i[0][2]],
        [T_i[1][0], T_i[1][1], T_i[1][2]],
        [T_i[2][0], T_i[2][1], T_i[2][2]],
    ]
    axis_rotated = mat3_vec(R_i, joint.axis)
    if joint.type == "prismatic":
        return [
            axis_rotated[0], 
            axis_rotated[1], 
            axis_rotated[2], 
            0,
            0,
            0,
        ]
    axis_normalized = axis_normalize(axis_rotated)
    v = cross(axis_normalized, sub(p_e, p_i))
    return [
        v[0], 
        v[1], 
        v[2], 
        axis_normalized[0], 
        axis_normalized[1], 
        axis_normalized[2]
    ]

    


def jacobian(fk: ChainFK) -> List[List[float]]:
    """N×6: row i belongs to `fk.joints[i]` (the transpose of the textbook 6×N)."""
    p_e = fk.p_e
    return [jacobian_row(joint, T_i, p_e) for joint, T_i in zip(fk.joints, fk.frames)]
