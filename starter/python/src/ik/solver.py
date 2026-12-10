"""ik/solver.py — One gradient-descent IK step (`/ik/solve_robot_step`) and,
for the final, the iterated solve (`/ik/solve_robot`).

The step, in textbook notation (J is m×n: m = 3 position-only, 6 full pose):

    e   = [p_target − p_e ; e_ω]                       (m)
    Δq  = α · Jᵀ · e                                   JacobianTranspose
    Δq  = α · Jᵀ · (J·Jᵀ + λ²·I)⁻¹ · e                 JacobianPseudoinverse
    q'  = q + Δq

Everything here is stateless: a step depends only on its arguments.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional

from fk.transforms import Mat3, Vec3, scale
from fk.urdf import Joint
from ik.jacobian import ChainFK, chain_fk, jacobian, rotation_of, sub
from ik.linalg import Matrix, Vector, add_scaled_identity, matmul, matvec, solve_linear, transpose
from ik.rotations import mat3_T, mat3_mul, rotation_angle, rotation_vector

JACOBIAN_TRANSPOSE = "JacobianTranspose"
JACOBIAN_PSEUDOINVERSE = "JacobianPseudoinverse"
METHODS = (JACOBIAN_TRANSPOSE, JACOBIAN_PSEUDOINVERSE)


@dataclass
class Target:
    position: Vec3
    R: Optional[Mat3]   # None for a position-only problem: the orientation is ignored


@dataclass
class StepParams:
    method: str         # one of METHODS
    alpha: float        # step_length, > 0
    damping: float      # λ >= 0 (used only by the pseudoinverse)


def error_vector(fk: ChainFK, target: Target) -> Vector:
    """`[p_target − p_e]`, plus `e_ω` = rotation vector of `R_target·R_eᵀ`
    for a full-pose target. Note the sign: target minus current."""
    e = sub(target.position, fk.p_e)
    if target.R is not None:
        e += rotation_vector(mat3_mul(target.R, mat3_T(rotation_of(fk.T_e))))
    return e


def jacobian_matrix(fk: ChainFK, m: int) -> Matrix:
    """The textbook m×n Jacobian: `J[k][i]` = entry k of joint i's row.
    m = 3 keeps only the linear part (v); m = 6 keeps all of it."""
    rows = jacobian(fk)
    return [[row[k] for row in rows] for k in range(m)]


def step_delta(J: Matrix, e: Vector, params: StepParams) -> Vector:
    """Δq (length n) for one step, from the m×n Jacobian `J` and the m-vector
    error `e` (see the module docstring for the two formulas).

    Available: `transpose`, `matmul`, `matvec`, `add_scaled_identity`,
    `solve_linear` (ik/linalg.py). Prefer solving a system over forming an
    inverse. `params.damping` is λ; the formula uses λ².
    """
    if params.method == "JacobianTranspose":
        return scale(matvec(transpose(J), e), params.alpha)
    elif params.method == "JacobianPseudoinverse":
        linear_operator = add_scaled_identity(matmul(J, transpose(J)), params.damping**2)
        y = solve_linear(linear_operator, e)
        return scale(matvec(transpose(J), y), params.alpha)


def step_from_fk(fk: ChainFK, positions: Dict[str, float], target: Target,
                 params: StepParams) -> Dict[str, float]:
    """One step from `positions`, reusing an FK of the chain at `positions`
    (so a solve runs FK once per iteration, not twice)."""
    m = 3 if target.R is None else 6
    dq = step_delta(jacobian_matrix(fk, m), error_vector(fk, target), params)
    return {j.name: positions.get(j.name, 0.0) + d for j, d in zip(fk.joints, dq)}


def ik_step(chain: List[Joint], positions: Dict[str, float], target: Target,
            params: StepParams) -> Dict[str, float]:
    """One step from `positions`; returns q' for every movable joint of the chain."""
    return step_from_fk(chain_fk(chain, positions), positions, target, params)


# ---------------------------------------------------------------------------
# The solve (/ik/solve_robot)
# ---------------------------------------------------------------------------


@dataclass
class SolveParams:
    position_tolerance: float      # m, > 0
    orientation_tolerance: float   # rad, > 0 (ignored for position-only)
    max_iterations: int            # >= 1: the most STEPS the solve may take


@dataclass
class PoseError:
    position: float                # ‖p_target − p_e‖
    orientation: Optional[float]   # angle of R_targetᵀ·R_e in [0, π]; None if position-only


@dataclass
class SolveResult:
    positions: Dict[str, float]    # every movable joint of the chain
    converged: bool
    error: PoseError               # of `positions`, the configuration returned
    iterations: int                # steps actually taken


def pose_error(fk: ChainFK, target: Target) -> PoseError:
    """The graded error measures (spec/IK_API.md, "/ik/solve_robot")."""
    d = sub(target.position, fk.p_e)
    position = math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2)
    orientation = None
    if target.R is not None:
        orientation = rotation_angle(mat3_mul(mat3_T(target.R), rotation_of(fk.T_e)))
    return PoseError(position, orientation)


def within_tolerance(err: PoseError, sp: SolveParams) -> bool:
    """"Below" the tolerances, strictly, and orientation only for a full pose."""
    if not err.position < sp.position_tolerance:
        return False
    return err.orientation is None or err.orientation < sp.orientation_tolerance


def clamp_to_limits(joints: List[Joint], positions: Dict[str, float]) -> Dict[str, float]:
    """Clamp revolute and prismatic joints to [lower, upper]; continuous joints
    have no limits. Returns a new dict."""
    out = dict(positions)
    for j in joints:
        if j.type in ("revolute", "prismatic"):
            out[j.name] = min(max(out[j.name], j.lower), j.upper)
    return out


def solve(chain: List[Joint], start: Dict[str, float], target: Target,
          step_params: StepParams, solve_params: SolveParams) -> SolveResult:
    """Iterate from `start` (spec/IK_API.md, "/ik/solve_robot"):

      1. measure the error of the current configuration;
      2. below both tolerances -> stop, converged;
      3. already taken max_iterations steps -> stop, not converged;
      4. otherwise step, clamp to the limits, and go back to 1.

    Building blocks: `chain_fk(chain, q)`, `pose_error(fk, target)`,
    `within_tolerance(err, solve_params)`, `step_from_fk(fk, q, target, step_params)`,
    `clamp_to_limits(fk.joints, q)`, and `SolveResult(...)`.
    """
    q = {j.name: start.get(j.name, 0.0) for j in chain if j.movable}
    n = 0
    while True:
        fk = chain_fk(chain, q)
        error = pose_error(fk, target)
        if within_tolerance(error, solve_params):
            return SolveResult(q, True, error, n)
        elif n >= solve_params.max_iterations:
            return SolveResult(q, False, error, n)
        else:
            q = step_from_fk(fk, q, target, step_params)
            q = clamp_to_limits(fk.joints, q)
            n += 1