"""Wire checks for /ik/solve_robot_step (category C). Start `make run` first."""

from __future__ import annotations

import ikcheck
from ikcheck import Report, call, close, first_match, load_robot
from test_jacobian_math import TWO_LINK
from test_step_math import two_link_reference

STEP_BODY = "src/ik_node.py IKNode._step_body() / parse_step_request()"


def _load(ros, report):
    """Load the two-link arm; its version, or 0 (with a recorded failure)."""
    version, _ = load_robot(ros, report, TWO_LINK, "tip", "two-link")
    return version


def _request(q, target, method, alpha, lam):
    return {"joint_state": {"name": ["shoulder", "elbow"], "position": list(q)},
            "endeffector_frame": "tip",
            "endeffector_pose": {"position": {"x": target[0], "y": target[1], "z": 0.0},
                                 "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
            "ik_position_only": True, "method": method, "step_length": alpha, "damping": lam}


def _q_next(report, label, reply):
    """{name: position} from configuration_solution, or None (recorded)."""
    if reply.get("result") is not True:
        report.check(label, False, f"result={reply.get('result')}, status={reply.get('status')!r}"[:60], "result=true",
                     where=STEP_BODY, why="a valid step request must succeed")
        return None
    sol = reply["values"].get("configuration_solution")
    try:
        q = dict(zip(sol["name"], sol["position"]))
    except (TypeError, KeyError):
        report.check(label, False, sol, "{name: [...], position: [...]}", where=STEP_BODY,
                     why="values.configuration_solution is a JointState: parallel name and position arrays")
        return None
    if set(q) != {"shoulder", "elbow"}:
        report.check(label, False, sorted(q), ["elbow", "shoulder"], where=STEP_BODY,
                     why="configuration_solution names every movable joint of the chain")
        return None
    return q


def test_steps_exact_and_stateless():
    report = Report("/ik/solve_robot_step on the two-link arm: exact, and the same answer every time")
    cases = [((0.3, 0.9), (1.2, 0.8), "JacobianTranspose", 0.05, 0.2, None),
             ((0.3, 0.9), (1.2, 0.8), "JacobianPseudoinverse", 0.05, 0.2, 0.2),
             ((0.1, 0.05), (1.5, 1.0), "JacobianPseudoinverse", 1.0, 1.0, 1.0)]
    first = {}
    with ikcheck.runtime() as ros:
        version = _load(ros, report)
        if version:
            for rep in range(2):
                for q, target, method, alpha, lam, ref_lam in cases:
                    label = f"pass {rep + 1}: {method[8:]} α={alpha} λ={lam}"
                    reply = call(report, ros, label, "/ik/solve_robot_step", _request(q, target, method, alpha, lam))
                    if reply is None:
                        continue
                    got = _q_next(report, label, reply)
                    if got is None:
                        continue
                    dq = two_link_reference(*q, target, alpha, ref_lam)
                    want = [q[0] + dq[0], q[1] + dq[1]]
                    gv = [got["shoulder"], got["elbow"]]
                    if rep == 1 and close(gv, want):
                        report.check(label + " (same as pass 1)", close(gv, first.get(label[8:], gv), 1e-12), gv,
                                     first.get(label[8:]), where=STEP_BODY,
                                     why="a step remembers nothing: the same request gives the same answer")
                        continue
                    first[label[8:]] = gv

                    def q_of(d):
                        return [q[0] + d[0], q[1] + d[1]]
                    cause = first_match(gv, {
                        "returned the start q: Δq was never added": list(q),
                        "returned Δq, not q + Δq": list(dq),
                        "sign flipped: e = p_target − p_e": q_of([-x for x in dq]),
                        "step_length was ignored (α = 1 used)": q_of(two_link_reference(*q, target, 1.0, ref_lam)),
                        "damping was ignored or read as 0": q_of(two_link_reference(*q, target, alpha, 0.0))
                        if ref_lam else None,
                        "method was ignored: the other formula ran": q_of(
                            two_link_reference(*q, target, alpha, None if ref_lam else lam)),
                    })
                    report.check(label, close(gv, want), gv, want, note=cause or "", where=STEP_BODY,
                                 why=cause or "the wire step must equal the offline step (test_step_math passes?): "
                                              "check how method, step_length, damping and endeffector_pose are read")
                    dv = reply["values"].get("description_version")
                    if dv != version:
                        report.check(label + ": description_version", False, dv, version,
                                     where="src/ik_node.py IKNode._run()", why="every reply carries description_version")
    report.finish()


def test_step_errors_carry_version():
    report = Report("/ik/solve_robot_step rejects bad requests with a status and the version")
    with ikcheck.runtime() as ros:
        version = _load(ros, report)
        if version:
            base = _request((0.0, 0.0), (1.0, 1.0), "JacobianTranspose", 0.1, 0.0)
            cases = [
                ("unknown endeffector_frame", {"endeffector_frame": "no_such_link"}, "src/ik_node.py _chain()",
                 "an end effector that is not a link of the robot is a request error"),
                ('method "Newton"', {"method": "Newton"}, "src/ik_node.py parse_step_request()",
                 "method must be JacobianTranspose or JacobianPseudoinverse"),
                ('step_length "big"', {"step_length": "big"}, "src/ik_node.py parse_step_request()",
                 "step_length must be a number"),
                ("pose without a position", {"endeffector_pose": {"orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}},
                 "src/ik_node.py parse_step_request()", "endeffector_pose.position (x, y, z numbers) is required"),
            ]
            for label, change, where, why in cases:
                req = dict(base)
                req.update(change)
                reply = call(report, ros, label, "/ik/solve_robot_step", req)
                if reply is None:
                    continue
                ok = reply.get("result") is False and bool(reply.get("status"))
                report.check(label, ok, f"result={reply.get('result')}, status={reply.get('status')!r}"[:60],
                             "result=false + a status", where=where, why=why)
                dv = reply["values"].get("description_version")
                report.check(f"{label}: description_version", dv == version, dv, version,
                             where="src/ik_node.py IKNode._run()", why="error replies carry description_version too")
            reply = call(report, ros, "after the errors, a good step", "/ik/solve_robot_step", base)
            if reply is not None:
                report.check("after the errors, a good step", reply.get("result") is True,
                             f"result={reply.get('result')}, status={reply.get('status')!r}"[:60], "result=true",
                             where="src/ik_node.py IKNode._run()", why="an error must not break the node")
    report.finish()

