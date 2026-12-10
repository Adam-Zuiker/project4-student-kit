"""Offline checks of the IK solve (no runtime). These mirror category D/E's
rules: honesty, limits, convergence on reachable targets, and full pose.

"Honest" is checked against error measures recomputed here (norm, and the
rotation angle via acos of the trace), not against src/'s pose_error.

The solve LOOP is also compared, step for step, with a reference loop that
reuses your chain_fk and step_from_fk (checked by the other tests) but does
its own measuring, stopping and clamping. When the two disagree, the loop is
re-run with common loop bugs to name the likely one.
"""

from __future__ import annotations

import math
import random
import time

from ikcheck import Report, close, fmt

from fk.urdf import parse_robot_description
from ik.jacobian import ChainIndex, chain_fk
from ik.solver import SolveParams, StepParams, Target, solve, step_from_fk
from test_jacobian_math import SPATIAL, TWO_LINK, long_chain

SOLVE = "src/ik/solver.py solve()"
STEP_CRASH = "your step raised, so no solve can work: run test_step_math for the details"
LOOP_ORDER = "measure → converged? → out of steps (n >= max_iterations)? → step → clamp → repeat"


def _chain(urdf, ee):
    return ChainIndex(parse_robot_description(urdf)).chain_to(ee)


def true_errors(chain, q, target):
    fk = chain_fk(chain, q)
    pos = math.dist(fk.p_e, target.position)
    if target.R is None:
        return pos, None
    R_e = [row[:3] for row in fk.T_e[:3]]
    trace = sum(target.R[k][i] * R_e[k][i] for i in range(3) for k in range(3))
    return pos, math.acos(max(-1.0, min(1.0, (trace - 1) / 2)))


def ref_loop(chain, start, target, step, sp, clamp="limited", extra_step=0, stop="strict", steps_per_iter=1,
             limit_first=False):
    """The spec's loop, plus knobs that reproduce common bugs."""
    movable = [j for j in chain if j.type in ("revolute", "continuous", "prismatic")]
    q = {j.name: start.get(j.name, 0.0) for j in movable}
    n = 0
    while True:
        pos, ori = true_errors(chain, q, target)
        if stop == "strict":
            done = pos < sp.position_tolerance and (ori is None or ori < sp.orientation_tolerance)
        else:
            done = pos <= sp.position_tolerance and (ori is None or ori <= sp.orientation_tolerance)
        if limit_first and n >= sp.max_iterations + extra_step:
            return q, False, n
        if done:
            return q, True, n
        if n >= sp.max_iterations + extra_step:
            return q, False, n
        for _ in range(steps_per_iter):
            q = step_from_fk(chain_fk(chain, q), q, target, step)
            for j in movable:
                if (clamp == "limited" and j.type in ("revolute", "prismatic")) or clamp == "all":
                    q[j.name] = min(max(q[j.name], j.lower), j.upper)
        n += 1


LOOP_BUGS = [
    ("joints are not clamped to their limits after each step (clamp_to_limits)", dict(clamp="none")),
    ("continuous joints were clamped too: they have no limits (their lower = upper = 0)", dict(clamp="all")),
    ("one step too many: stop once n >= max_iterations, BEFORE stepping", dict(extra_step=1)),
    ("one step too few: stop once n >= max_iterations, not n >= max_iterations − 1", dict(extra_step=-1)),
    ("the out-of-steps check runs before the converged check: a last step that lands within tolerance must "
     "report converged=True", dict(limit_first=True)),
    ("converged uses <=: the spec says strictly below the tolerances", dict(stop="loose")),
    ("two steps per iteration: step once, then measure again", dict(steps_per_iter=2)),
]


def run_solve(report, label, chain, start, target, step, sp):
    ok, res = report.attempt(f"{label}: solve()", solve, chain, start, target, step, sp, where=SOLVE)
    if not ok:
        return None
    if not hasattr(res, "positions"):
        report.check(f"{label}: solve()", False, type(res).__name__, "SolveResult", where=SOLVE,
                     why="return SolveResult(positions, converged, error, iterations) on every path")
        return None
    return res


def check_honest(report, label, chain, res, target, sp):
    """final_error describes the configuration returned; converged agrees with it."""
    movable = {j.name for j in chain if j.type in ("revolute", "continuous", "prismatic")}
    if not report.check(f"{label}: returns every movable joint", set(res.positions) == movable,
                        sorted(res.positions), sorted(movable), where=SOLVE,
                        why="positions holds one value per movable joint of the chain"):
        return
    pos, ori = true_errors(chain, res.positions, target)
    report.check(f"{label}: final_error.position", abs(res.error.position - pos) <= 1e-6, res.error.position, pos,
                 where=SOLVE, why="final_error must be measured on the configuration RETURNED: after the last "
                                  "step and clamp, not before")
    if ori is None:
        report.check(f"{label}: final_error.orientation", res.error.orientation is None, res.error.orientation, None,
                     where="src/ik/solver.py pose_error()", why="a position-only target has no orientation error")
    else:
        report.check(f"{label}: final_error.orientation",
                     res.error.orientation is not None and abs(res.error.orientation - ori) <= 1e-6,
                     res.error.orientation, ori, where="src/ik/solver.py pose_error()",
                     why="orientation error = rotation_angle(R_targetᵀ·R_e) of the configuration returned")
    claimed_ok = (not res.converged) or (pos < sp.position_tolerance and (ori is None or ori < sp.orientation_tolerance))
    report.check(f"{label}: converged={res.converged} is true", claimed_ok, f"pos {fmt(pos, 6)}",
                 f"< {sp.position_tolerance}", where=SOLVE,
                 why="report converged=True only when the returned configuration is below both tolerances")
    report.check(f"{label}: 0 <= iterations <= max", 0 <= res.iterations <= sp.max_iterations, res.iterations,
                 f"0..{sp.max_iterations}", where=SOLVE, why="iterations counts the steps taken; never more than "
                                                              "max_iterations")
    bad = [f"{j.name}={fmt(res.positions[j.name])} ∉ [{j.lower}, {j.upper}]" for j in chain
           if j.type in ("revolute", "prismatic") and not j.lower - 1e-9 <= res.positions[j.name] <= j.upper + 1e-9]
    report.check(f"{label}: within joint limits", not bad, "; ".join(bad) or "all within", "all within",
                 where="src/ik/solver.py clamp_to_limits()", why="clamp revolute and prismatic joints after each step")


def check_loop(report, label, chain, start, target, step, sp, res):
    """The loop takes the same steps as the reference loop."""
    ok, ref = report.attempt(f"{label}: spec loop (with your step)", ref_loop, chain, start, target, step, sp,
                             where="src/ik/solver.py step_from_fk() / step_delta()", why=STEP_CRASH)
    if not ok:
        return
    q, conv, n = ref
    got = f"{res.iterations} steps, conv={res.converged}"
    want = f"{n} steps, conv={conv}"
    if set(res.positions) == set(q):
        worst = max(q, key=lambda k: abs(res.positions[k] - q[k]))
        if abs(res.positions[worst] - q[worst]) > 1e-7:
            got += f", {worst}={fmt(res.positions[worst])}"
            want += f", {worst}={fmt(q[worst])}"
    if res.iterations == n and res.converged == conv and close(res.positions, q, 1e-7):
        report.check(f"{label}: same steps as spec loop", True, got, want)
        return
    cause = None
    for name, knobs in LOOP_BUGS:
        try:
            bq, bconv, bn = ref_loop(chain, start, target, step, sp, **knobs)
        except Exception:  # noqa: BLE001
            continue
        if res.iterations == bn and res.converged == bconv and close(res.positions, bq, 1e-7):
            cause = name
            break
    report.check(f"{label}: same steps as spec loop", False, got, want, note=cause or "", where=SOLVE,
                 why=cause or f"follow the spec loop exactly: {LOOP_ORDER}")


def solve_case(report, label, chain, start, target, step, sp, must_converge=None, loop=True):
    res = run_solve(report, label, chain, start, target, step, sp)
    if res is None:
        return None
    check_honest(report, label, chain, res, target, sp)
    if loop:
        check_loop(report, label, chain, start, target, step, sp, res)
    if must_converge is not None:
        report.check(f"{label}: converged", res.converged == must_converge, res.converged, must_converge, where=SOLVE,
                     why=("a reachable target near the start must converge: check the step and the loop order "
                          f"({LOOP_ORDER})") if must_converge else "an unreachable target can never converge")
    return res


def test_reachable_position_targets_converge_with_both_methods():
    report = Report("solve() reaches reachable position targets (JT and damped/undamped pseudoinverse)")
    cases = [
        ("two-link JT", TWO_LINK, "tip", {"shoulder": 0.4, "elbow": 1.1}, {"shoulder": 0.2, "elbow": 1.3},
         StepParams("JacobianTranspose", 0.2, 0.0)),
        ("two-link DLS", TWO_LINK, "tip", {"shoulder": 0.4, "elbow": 1.1}, {"shoulder": 0.2, "elbow": 1.3},
         StepParams("JacobianPseudoinverse", 0.5, 0.01)),
        ("spatial pinv", SPATIAL, "tool", {"j1": 0.4, "slide": 0.2, "j3": 0.7, "j4": -0.5},
         {"j1": 0.3, "slide": 0.1, "j3": 0.9, "j4": -0.4}, StepParams("JacobianPseudoinverse", 0.5, 0.0)),
    ]
    sp = SolveParams(1e-4, 1e-3, 2000)
    for label, urdf, ee, q_goal, q_start, params in cases:
        chain = _chain(urdf, ee)
        target = Target(chain_fk(chain, q_goal).p_e, None)
        solve_case(report, label, chain, q_start, target, params, sp, must_converge=True)
    report.finish()


def test_already_at_target_takes_zero_steps():
    report = Report("solve() iteration counting: 0 steps at the target, strict tolerances, max_iterations")
    chain = _chain(TWO_LINK, "tip")
    q = {"shoulder": 0.4, "elbow": 1.1}
    target = Target(chain_fk(chain, q).p_e, None)
    res = run_solve(report, "start at the target", chain, q, target, StepParams("JacobianTranspose", 0.1, 0.0),
                    SolveParams(1e-4, 1e-3, 50))
    if res is not None:
        report.check("start at the target: converged after 0 steps", res.converged and res.iterations == 0,
                     f"converged={res.converged}, iterations={res.iterations}", "converged=True, iterations=0",
                     where=SOLVE, why=f"measure BEFORE stepping: {LOOP_ORDER}")
        report.check("start at the target: q unchanged", close(res.positions, q, 1e-12), res.positions, q,
                     where=SOLVE, why="a solve that takes no step returns the start configuration")
    res = run_solve(report, "error exactly = tolerance (0.5)", chain, {"shoulder": 0.0, "elbow": 0.0},
                    Target((2.5, 0.0, 0.0), None), StepParams("JacobianTranspose", 0.1, 0.0), SolveParams(0.5, 1e-3, 1))
    if res is not None:
        report.check("error exactly = tolerance (0.5): not converged", not res.converged and res.iterations == 1,
                     f"converged={res.converged}, iterations={res.iterations}", "converged=False, iterations=1",
                     where="src/ik/solver.py within_tolerance()",
                     why="converged means strictly BELOW the tolerance: error < tol, not <=")
    start, goal = {"shoulder": 0.2, "elbow": 1.3}, Target(chain_fk(chain, {"shoulder": 0.4, "elbow": 1.1}).p_e, None)
    jt = StepParams("JacobianTranspose", 0.2, 0.0)
    ok, ref = report.attempt("spec loop (with your step)", ref_loop, chain, start, goal, jt,
                             SolveParams(1e-4, 1e-3, 5000), where="src/ik/solver.py step_from_fk() / step_delta()",
                             why=STEP_CRASH)
    needed = ref[2] if ok else 0
    label = f"converges on the LAST allowed step (max_iterations={needed})"
    res = run_solve(report, label, chain, start, goal, jt, SolveParams(1e-4, 1e-3, needed)) if ok else None
    if res is not None:
        report.check(label, res.converged and res.iterations == needed,
                     f"converged={res.converged}, iterations={res.iterations}",
                     f"converged=True, iterations={needed}", where=SOLVE,
                     why="after the last step, measure and check convergence BEFORE the out-of-steps check: "
                         + LOOP_ORDER)
    far = Target((0.0, 1.9, 0.0), None)
    for max_it in (1, 7):
        solve_case(report, f"max_iterations={max_it}, far target", chain, {"shoulder": 0.1, "elbow": 0.2}, far,
                   StepParams("JacobianTranspose", 0.05, 0.0), SolveParams(1e-6, 1e-3, max_it), must_converge=False)
    report.finish()


def test_unreachable_is_honest_limited_and_fast():
    report = Report("solve(): unreachable targets, joint limits (revolute, prismatic, continuous), speed")
    chain = _chain(TWO_LINK, "tip")
    sp = SolveParams(1e-4, 1e-3, 500)
    res = solve_case(report, "3 m away (reach 2 m)", chain, {"shoulder": 0.3, "elbow": 0.5}, Target((3.0, 0.0, 0.0), None),
                     StepParams("JacobianTranspose", 0.1, 0.0), sp, must_converge=False)
    if res is not None:
        report.check("3 m away: used all 500 steps", res.iterations == 500, res.iterations, 500, where=SOLVE,
                     why="an unreachable target keeps stepping until max_iterations")
    limited = TWO_LINK.replace('<origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/>',
                               '<origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="0.2" upper="0.6"/>')
    solve_case(report, "elbow limited to [0.2, 0.6]", _chain(limited, "tip"), {"shoulder": 0.0, "elbow": 0.4},
               Target((1.0, 1.0, 0.0), None), StepParams("JacobianPseudoinverse", 0.5, 0.05), sp)
    spatial = _chain(SPATIAL, "tool")
    far = chain_fk(spatial, {"j1": 0.2, "slide": 1.6, "j3": 2.4, "j4": 0.3}).p_e
    solve_case(report, "spatial: slide limit 1, continuous j3", spatial, {"j1": 0.1, "slide": 0.8, "j3": 1.5, "j4": 0.2},
               Target(far, None), StepParams("JacobianPseudoinverse", 0.5, 0.05), SolveParams(1e-4, 1e-3, 300))
    chain = _chain(long_chain(10), "l10")
    target = Target((50.0, 50.0, 50.0), None)
    sp = SolveParams(1e-4, 1e-3, 2000)
    t0 = time.monotonic()
    res = solve_case(report, "10 joints, 2000 steps", chain, {}, target, StepParams("JacobianPseudoinverse", 0.1, 0.1),
                     sp, must_converge=False, loop=False)
    elapsed = time.monotonic() - t0
    if res is not None:
        report.check("10 joints, 2000 steps: time", elapsed < 2.5, f"{elapsed:.2f} s", "< 2.5 s (spec: < 5 s)",
                     where=SOLVE, why="run chain_fk ONCE per iteration and reuse it for the error and the step "
                                      "(step_from_fk), and keep per-step work O(n)")
    report.finish()


def test_full_pose_on_a_seven_joint_arm():
    report = Report("solve() with a full-pose target (position + orientation) on a 7-joint arm")
    rng = random.Random(21)
    chain = _chain(long_chain(7, seed=4), "l7")
    for k in range(3):
        q_goal = {f"q{i}": rng.uniform(-1, 1) for i in range(7)}
        q_start = {key: v + rng.uniform(-0.15, 0.15) for key, v in q_goal.items()}
        fk = chain_fk(chain, q_goal)
        target = Target(fk.p_e, [row[:3] for row in fk.T_e[:3]])
        solve_case(report, f"pose {k}", chain, q_start, target, StepParams("JacobianPseudoinverse", 0.5, 0.01),
                   SolveParams(1e-4, 1e-4, 1000), must_converge=True, loop=(k == 0))
    report.finish()
