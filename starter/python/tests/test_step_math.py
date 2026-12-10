"""Offline checks of one IK step and of the rotation helpers (no runtime).

The two-link reference is written in closed form, independently of src/:
p_e = (c1 + c12, s1 + s12), and the damped step is solved in the n×n form
(JᵀJ + λ²I)·Δq = α·Jᵀe with Cramer's rule, so neither your solve_linear nor
your step_delta is used to compute what they are compared against.
"""

from __future__ import annotations

import math
import random

import ikcheck
from ikcheck import Report, axis_angle_matrix, close, first_match, fmt, mat_mul, mat_T, mat_vec

from fk.transforms import quat_from_axis_angle, quat_to_rotation_matrix
from fk.urdf import parse_robot_description
from ik.jacobian import ChainIndex, chain_fk
from ik.rotations import rotation_angle, rotation_vector
from ik.solver import StepParams, Target, error_vector, ik_step, jacobian_matrix
from test_jacobian_math import SPATIAL, TWO_LINK

TOL = 1e-9
STEP = "src/ik/solver.py step_delta()"
ERR = "src/ik/solver.py error_vector()"


def two_link_reference(q1, q2, target, alpha, lam=None):
    """Closed-form Δq for the spec's two-link arm (link lengths 1, 1)."""
    s1, c1, s12, c12 = math.sin(q1), math.cos(q1), math.sin(q1 + q2), math.cos(q1 + q2)
    p = (c1 + c12, s1 + s12)
    e = (target[0] - p[0], target[1] - p[1])
    j1 = (-s1 - s12, c1 + c12)
    j2 = (-s12, c12)
    g = (j1[0] * e[0] + j1[1] * e[1], j2[0] * e[0] + j2[1] * e[1])
    if lam is None:
        return alpha * g[0], alpha * g[1]
    a, b, d = j1[0] ** 2 + j1[1] ** 2 + lam ** 2, j1[0] * j2[0] + j1[1] * j2[1], j2[0] ** 2 + j2[1] ** 2 + lam ** 2
    det = a * d - b * b
    return alpha * (d * g[0] - b * g[1]) / det, alpha * (a * g[1] - b * g[0]) / det


def _two_link_step(report, label, q, target, method, alpha, lam):
    """Δq from src's ik_step, or None (with a recorded failure)."""
    chain = ChainIndex(parse_robot_description(TWO_LINK)).chain_to("tip")
    ok, out = report.attempt(label, ik_step, chain, {"shoulder": q[0], "elbow": q[1]},
                             Target((target[0], target[1], 0.0), None), StepParams(method, alpha, lam),
                             where=STEP, why=f'it raised for method "{method}": check the method names '
                                             '("JacobianTranspose", "JacobianPseudoinverse") and that every '
                                             'branch returns a list of n numbers')
    if not ok:
        return None
    if not isinstance(out, dict) or set(out) != {"shoulder", "elbow"}:
        report.check(label, False, out, "{shoulder, elbow}", note="ik_step must return q' for every movable joint",
                     where="src/ik/solver.py step_from_fk()", why="return {joint name: q + Δq} for fk.joints")
        return None
    return out["shoulder"] - q[0], out["elbow"] - q[1]


def _step_check(report, label, got, want, candidates, default_where=STEP, default_why=""):
    if got is None:
        return
    if close(got, want, TOL):
        report.check(label, True, got, want)
        return
    cause = first_match(got, candidates, tol=1e-7)
    where = default_where
    if cause and cause.startswith("sign"):
        where = f"{ERR} or {STEP}"
    report.check(label, False, got, want, note=cause or default_why, where=where, why=cause or default_why)


def test_jacobian_transpose_step_matches_closed_form():
    report = Report("JacobianTranspose step on the two-link arm: Δq = α·Jᵀ·e")
    for q, target, alpha in (((0.3, 0.9), (1.2, 0.8), 0.05), ((0.0, 0.0), (1.9, 0.3), 0.1),
                             ((-1.0, 2.0), (0.5, -1.2), 0.37)):
        label = f"q={fmt(q)} → {fmt(target)}, α={alpha}"
        got = _two_link_step(report, label, q, target, "JacobianTranspose", alpha, 0.2)
        want = two_link_reference(*q, target, alpha)
        _step_check(report, label, got, want, {
            "sign flipped: e = p_target − p_e (target minus current)": [-x for x in want],
            "α (step_length) not applied": two_link_reference(*q, target, 1.0),
            "α applied twice": [alpha * x for x in want],
            "the pseudoinverse formula ran for JacobianTranspose (check the method names)":
                two_link_reference(*q, target, alpha, 0.2),
        }, default_why="Δq ≠ α·Jᵀ·e: check matvec(transpose(J), e) and the scaling by α")
    report.finish()


def test_damped_least_squares_step_matches_closed_form():
    report = Report("JacobianPseudoinverse (damped) on the two-link arm: Δq = α·Jᵀ(J·Jᵀ + λ²I)⁻¹e")
    for lam in (0.05, 0.2, 1.0):
        for q, target, alpha in (((0.3, 0.9), (1.2, 0.8), 0.05), ((0.1, 0.05), (1.5, 1.0), 1.0)):
            label = f"λ={lam}, q={fmt(q)}, α={alpha}"
            got = _two_link_step(report, label, q, target, "JacobianPseudoinverse", alpha, lam)
            want = two_link_reference(*q, target, alpha, lam)
            _step_check(report, label, got, want, {
                "damping added as λ, not λ²": two_link_reference(*q, target, alpha, math.sqrt(lam)),
                "damping not added at all (λ ignored)": two_link_reference(*q, target, alpha, 0.0),
                "sign flipped: e = p_target − p_e (target minus current)": [-x for x in want],
                "α (step_length) not applied": two_link_reference(*q, target, 1.0, lam),
                "the JacobianTranspose formula ran for JacobianPseudoinverse (check the method names)":
                    two_link_reference(*q, target, alpha),
                "damping added as 2λ, not λ² (add_scaled_identity takes λ²)":
                    two_link_reference(*q, target, alpha, math.sqrt(2 * lam)),
            }, default_why="Δq ≠ α·Jᵀ·y with (J·Jᵀ + λ²I)·y = e: check matmul(J, transpose(J)), "
                           "add_scaled_identity(…, λ²), solve_linear, then matvec(transpose(J), y)")
    report.finish()


def test_undamped_pseudoinverse_hits_the_linearized_target():
    report = Report("undamped pseudoinverse (λ = 0) on the spatial chain: J·Δq = α·e exactly")
    chain = ChainIndex(parse_robot_description(SPATIAL)).chain_to("tool")
    q = {"j1": 0.4, "slide": 0.2, "j3": 0.7, "j4": -0.5}
    fk = chain_fk(chain, q)
    target = Target((fk.p_e[0] + 0.05, fk.p_e[1] - 0.02, fk.p_e[2] + 0.03), None)
    alpha = 0.5
    ok, out = report.attempt("step with 4 joints, m = 3, λ = 0", ik_step, chain, q, target,
                             StepParams("JacobianPseudoinverse", alpha, 0.0), where=STEP,
                             why="solve the m×m system (J·Jᵀ + λ²I)·y = e (3×3 here, invertible), not the n×n "
                                 "JᵀJ (4×4 here, singular at λ = 0)")
    if ok:
        J, e = jacobian_matrix(fk, 3), error_vector(fk, target)
        dq = [out[j.name] - q[j.name] for j in fk.joints]
        Jdq = [sum(J[k][i] * dq[i] for i in range(len(dq))) for k in range(3)]
        want = [alpha * x for x in e]
        jt = [alpha * sum(J[k][i] * e[k] for k in range(3)) for i in range(len(dq))]
        cause = None
        if not close(Jdq, want, 1e-9):
            if close(dq, jt, 1e-9):
                cause = "Δq = α·Jᵀ·e: the JacobianTranspose formula ran (check the method names)"
            elif close(Jdq, [-x for x in want], 1e-9):
                cause = "sign flipped: e = p_target − p_e (target minus current)"
            elif close(Jdq, e, 1e-9):
                cause = "α (step_length) not applied"
        report.check("J·Δq", close(Jdq, want, 1e-9), Jdq, want, note=cause or "", where=STEP,
                     why=cause or "with λ = 0 the step must satisfy J·Δq = α·e: Δq = α·Jᵀ·y, (J·Jᵀ)·y = e")
    report.finish()


def test_rotation_vector_and_angle():
    report = Report("rotation_angle(R) and rotation_vector(R) = θ·u, θ from 0 to π")
    rng = random.Random(5)
    where = "src/ik/rotations.py"
    for theta in (0.0, 1e-8, 0.3, 1.5, 3.0, math.pi - 1e-7, math.pi):
        axis = [rng.uniform(-1, 1) for _ in range(3)]
        n = math.sqrt(sum(a * a for a in axis))
        u = [a / n for a in axis]
        R = quat_to_rotation_matrix(quat_from_axis_angle(tuple(u), theta))
        name = f"θ={fmt(theta, 8)}"
        ok, ang = report.attempt(f"{name} angle", rotation_angle, R, where=f"{where} rotation_angle()")
        if ok:
            report.check(f"{name} angle", abs(ang - theta) < 1e-6, ang, theta, where=f"{where} rotation_angle()",
                         why="θ = atan2(‖v‖/2, (trace − 1)/2), v = (R32−R23, R13−R31, R21−R12)")
        ok, rv = report.attempt(f"{name} vector", rotation_vector, R, where=f"{where} rotation_vector()")
        if not ok:
            continue
        want = [theta * c for c in u]
        good = close(rv, want, 1e-6) or (theta > math.pi - 1e-6 and close(rv, [-x for x in want], 1e-6))
        cause = None if good else first_match(rv, {
            "returned v/2 = sin θ·u: scale by θ/sin θ": [math.sin(theta) * c for c in u],
            "returned the unit axis u without θ": u,
            "sign flipped: v is (R32−R23, R13−R31, R21−R12)": [-x for x in want]}, tol=1e-6)
        if not good and cause is None and theta > 3.0:
            cause = "near θ = π, v ≈ 0: read the axis from (R + I)/2 instead"
        report.check(f"{name} vector", good, rv, want, note=cause or "", where=f"{where} rotation_vector()",
                     why=cause or "θ·u = θ·v / (2 sin θ), with the limits at θ → 0 and θ → π")
    report.finish()


def test_full_pose_error_vector_is_zero_at_the_target():
    report = Report("full-pose error_vector = [p_target − p_e ; rotation vector of R_target·R_eᵀ]")
    chain = ChainIndex(parse_robot_description(SPATIAL)).chain_to("tool")
    fk = chain_fk(chain, {"j1": 0.4, "slide": -0.3, "j3": 2.5, "j4": -1.1})
    R_e = [row[:3] for row in fk.T_e[:3]]
    ok, e = report.attempt("at the target itself", error_vector, fk, Target(fk.p_e, R_e), where=ERR)
    if ok:
        report.check("at the target itself", isinstance(e, list) and len(e) == 6 and close(e, [0.0] * 6, 1e-9),
                     e, [0.0] * 6, where=ERR, why="a full-pose error has 6 entries and is zero at the target")
    u, theta, dp = [0.6, 0.0, 0.8], 0.4, [0.05, -0.02, 0.03]
    R_t = mat_mul(axis_angle_matrix(u, theta), R_e)
    p_t = [fk.p_e[k] + dp[k] for k in range(3)]
    want = dp + [theta * c for c in u]
    ok, e = report.attempt("offset (0.05, −0.02, 0.03), 0.4 rad about (0.6, 0, 0.8)", error_vector, fk,
                           Target(p_t, R_t), where=ERR)
    if ok:
        cause = first_match(e, {
            "position part sign flipped: p_target − p_e": [-x for x in dp] + [theta * c for c in u],
            "orientation part sign flipped: use R_target·R_eᵀ, not R_e·R_targetᵀ": dp + [-theta * c for c in u],
            "orientation in the end-effector frame: use R_target·R_eᵀ, not R_eᵀ·R_target":
                dp + mat_vec(mat_T(R_e), [theta * c for c in u]),
            "orientation part missing (only 3 entries)": dp}, tol=1e-6)
        report.check("offset (0.05, −0.02, 0.03), 0.4 rad about (0.6, 0, 0.8)", close(e, want, 1e-6), e, want,
                     note=cause or "", where=ERR,
                     why=cause or "e = [p_target − p_e ; rotation_vector(R_target·R_eᵀ)]")
    q = {"j1": 0.4, "slide": -0.3, "j3": 2.5, "j4": -1.1}
    frames, T_e, _ = ikcheck.ref_chain_fk(chain, q)
    movable = [j for j in chain if j.type in ("revolute", "continuous", "prismatic")]
    rows = [ikcheck.jacobian_row_candidates(j, T, ikcheck.pos_of(T_e))["correct"] for j, T in zip(movable, frames)]
    alpha, lam = 0.5, 0.3
    J6 = mat_T(rows)
    A = [[sum(J6[r][k] * J6[c][k] for k in range(len(rows))) + (lam * lam if r == c else 0.0) for c in range(6)]
         for r in range(6)]
    y = ikcheck.ref_solve_variants(A, want)["correct"]
    dq_want = [alpha * v for v in mat_vec(rows, y)]
    J3 = J6[:3]
    A3 = [[sum(J3[r][k] * J3[c][k] for k in range(len(rows))) + (lam * lam if r == c else 0.0) for c in range(3)]
          for r in range(3)]
    dq_pos_only = [alpha * v for v in mat_vec(mat_T(J3), ikcheck.ref_solve_variants(A3, dp)["correct"])]
    label = "full-pose damped step (λ=0.3, α=0.5) to that target"
    ok, out = report.attempt(label, ik_step, chain, q, Target(p_t, R_t), StepParams("JacobianPseudoinverse", alpha, lam),
                             where="src/ik/solver.py step_from_fk()",
                             why="a full-pose target needs m = 6: a 6-row J and a 6-entry e")
    if ok:
        dq = [out.get(j.name, float("nan")) - q[j.name] for j in movable]
        cause = None
        if close(dq, dq_pos_only, 1e-7):
            cause = "the orientation was ignored: a full-pose target (R given) uses m = 6 rows of J and 6 entries of e"
        report.check(label, close(dq, dq_want, 1e-7), dq, dq_want, note=cause or "",
                     where="src/ik/solver.py step_from_fk() / jacobian_matrix()",
                     why=cause or "with m = 6, J is 6×n (linear rows then angular rows) and e = [e_p ; e_ω]")
    report.finish()
