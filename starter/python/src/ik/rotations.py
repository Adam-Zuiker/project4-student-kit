"""ik/rotations.py — Orientation error for full-pose IK (spec/IK_API.md,
"Rotations").

  - `rotation_angle(R)`   the geodesic angle of R, in [0, π]. The solve's
                          reported orientation error is the angle of R_targetᵀ·R_e.
  - `rotation_vector(R)`  θ·u (axis × angle). The full-pose step's e_ω is the
                          rotation vector of R_target·R_eᵀ: "the rotation still
                          needed, expressed in the root frame".

Both read the skew part `v = (R32−R23, R13−R31, R21−R12)`, which equals
`2·sin θ·u` for a rotation matrix, and the trace, which equals `1 + 2·cos θ`.
"""

from __future__ import annotations

import math
from typing import List

from fk.transforms import Mat3

# Below this sin θ, θ·v/(2 sin θ) is numerically unsafe; use the limits instead.
_SIN_EPS = 1e-6


def mat3_mul(A: Mat3, B: Mat3) -> Mat3:
    return [[sum(A[r][k] * B[k][c] for k in range(3)) for c in range(3)] for r in range(3)]


def mat3_T(A: Mat3) -> Mat3:
    return [[A[c][r] for c in range(3)] for r in range(3)]


def _skew_part(R: Mat3) -> List[float]:
    return [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]]


def rotation_angle(R: Mat3) -> float:
    """θ = atan2(‖v‖/2, (trace − 1)/2), in [0, π]. atan2 (not acos) stays
    accurate near 0 and π, and tolerates a trace slightly outside [−1, 3]."""
    v = _skew_part(R)
    trace = R[0][0] + R[1][1] + R[2][2]
    return math.atan2(math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2) / 2.0, (trace - 1.0) / 2.0)


def rotation_vector(R: Mat3) -> List[float]:
    """θ·u, with θ in [0, π]."""
    theta = rotation_angle(R)
    v = _skew_part(R)
    s = math.sin(theta)
    if s > _SIN_EPS:
        # ‖v‖ = 2 sin θ, so θ·u = θ·v / (2 sin θ).
        k = theta / (2.0 * s)
        return [k * v[0], k * v[1], k * v[2]]
    if theta < math.pi / 2:
        # θ -> 0: θ/(2 sin θ) -> 1/2.
        return [0.5 * v[0], 0.5 * v[1], 0.5 * v[2]]
    # θ ≈ π: v vanishes, so read the axis off R = 2uuᵀ − I, i.e. uuᵀ = (R + I)/2.
    # Use the largest diagonal entry of (R + I)/2 for a well-conditioned column.
    d = [(R[i][i] + 1.0) / 2.0 for i in range(3)]
    k = max(range(3), key=lambda i: d[i])
    uk = math.sqrt(max(d[k], 0.0))
    u = [(R[i][k] + R[k][i]) / (4.0 * uk) if i != k else uk for i in range(3)]
    norm = math.sqrt(sum(c * c for c in u))
    u = [c / norm for c in u]
    # Either sign is valid at exactly π; just short of π, agree with v.
    if sum(a * b for a, b in zip(u, v)) < 0:
        u = [-c for c in u]
    return [theta * c for c in u]
