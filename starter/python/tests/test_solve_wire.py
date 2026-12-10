"""Wire check for /ik/solve_robot (categories D/E shape). Start `make run` first."""

from __future__ import annotations

import math

import ikcheck
from ikcheck import Report, call, fmt
from test_step_wire import _load, _request

SOLVE_BODY = "src/ik_node.py IKNode._solve_body()"


def _solve_request(q, target, method, alpha, lam, max_it):
    req = _request(q, target, method, alpha, lam)
    req.update({"position_tolerance": 1e-4, "orientation_tolerance": 1e-3, "max_iterations": max_it})
    return req


def _tip(q):
    s, e = q["shoulder"], q["elbow"]
    return math.cos(s) + math.cos(s + e), math.sin(s) + math.sin(s + e)


def test_solve_reachable_and_unreachable_honestly():
    report = Report("/ik/solve_robot on the two-link arm: reachable (1.2, 0.8) and unreachable (3, 0)")
    with ikcheck.runtime() as ros:
        version = _load(ros, report)
        if version:
            for target, should_converge in (((1.2, 0.8), True), ((3.0, 0.0), False)):
                name = f"target {fmt(target)}"
                reply = call(report, ros, name, "/ik/solve_robot",
                             _solve_request((0.3, 0.9), target, "JacobianPseudoinverse", 0.5, 0.01, 500), timeout=30)
                if reply is None:
                    continue
                v = reply["values"]
                missing = [k for k in ("configuration_solution", "converged", "final_error", "iterations") if k not in v]
                if not report.check(f"{name}: reply fields", not missing, f"missing {missing}" if missing else "all",
                                    "configuration_solution, converged, final_error, iterations", where=SOLVE_BODY,
                                    why="the reply values must carry every field of the spec, even when not converged"):
                    continue
                report.check(f"{name}: result == converged", reply.get("result") == v["converged"],
                             f"result={reply.get('result')}, converged={v['converged']}", "equal", where=SOLVE_BODY,
                             why="result is true exactly when converged is true (not-converged is result=false)")
                report.check(f"{name}: converged", v["converged"] is should_converge, v["converged"], should_converge,
                             where="src/ik/solver.py solve()",
                             why="the reachable target must converge within 500 steps, the unreachable one never")
                sol = v["configuration_solution"]
                try:
                    q = dict(zip(sol["name"], sol["position"]))
                    x, y = _tip(q)
                except (TypeError, KeyError) as exc:
                    report.check(f"{name}: configuration_solution", False, f"{type(exc).__name__}: {exc}",
                                 "{name: [shoulder, elbow], position: [...]}", where=SOLVE_BODY,
                                 why="configuration_solution is a JointState naming every movable joint")
                    continue
                true_err = math.hypot(target[0] - x, target[1] - y)
                fe = v["final_error"] if isinstance(v["final_error"], dict) else {}
                report.check(f"{name}: final_error.position", isinstance(fe.get("position"), (int, float))
                             and abs(fe["position"] - true_err) <= 1e-4, fe.get("position"), true_err,
                             where=SOLVE_BODY, why="final_error describes configuration_solution, the q returned")
                report.check(f"{name}: final_error.orientation", fe.get("orientation", "missing") is None,
                             fe.get("orientation", "missing"), None, where=SOLVE_BODY,
                             why="a position-only solve reports orientation null")
                report.check(f"{name}: within limits [-3, 3]", all(-3 - 1e-4 <= p <= 3 + 1e-4 for p in q.values()),
                             list(q.values()), "all in [-3, 3]", where="src/ik/solver.py clamp_to_limits()",
                             why="clamp revolute and prismatic joints after each step")
                report.check(f"{name}: iterations", isinstance(v["iterations"], int) and 0 <= v["iterations"] <= 500,
                             v["iterations"], "0..500", where=SOLVE_BODY, why="iterations counts the steps taken")
                report.check(f"{name}: description_version", v.get("description_version") == version,
                             v.get("description_version"), version, where="src/ik_node.py IKNode._run()",
                             why="every reply carries description_version")
    report.finish()
