"""Wire checks for /ik/robot_jacobian (categories A and B plumbing).
Start `make run` first."""

from __future__ import annotations

import ikcheck
from ikcheck import Report, call, load_robot

TWO_LINK = """<robot name="two_link">
  <link name="base"/><link name="upper"/><link name="fore"/><link name="tip"/>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="tip_mount" type="fixed"><parent link="fore"/><child link="tip"/>
    <origin xyz="1 0 0"/></joint>
</robot>"""

PROBE = {"joint_state": {"name": [], "position": []}, "endeffector_frame": "tip"}


def expect_error(report, ros, label, service, req, version, where, why):
    """An invalid request: result false, a non-empty status, and the version."""
    reply = call(report, ros, label, service, req)
    if reply is None:
        return
    ok = reply.get("result") is False and bool(reply.get("status"))
    got = f"result={reply.get('result')}, status={reply.get('status')!r}"[:60]
    report.check(label, ok, got, "result=false + a status message", where=where, why=why)
    if ok:
        dv = reply["values"].get("description_version")
        report.check(f"{label}: description_version", dv == version, dv, version, where="src/ik_node.py IKNode._run()",
                     why="error replies carry values.description_version too")


def test_errors_carry_version_and_service_survives():
    report = Report("/ik/robot_jacobian rejects bad requests with a status and the version, then keeps working")
    with ikcheck.runtime() as ros:
        version, _ = load_robot(ros, report, TWO_LINK, "tip", "two-link")
        if version:
            parse = "src/ik_node.py parse_joint_state()"
            cases = [
                ("unknown endeffector_frame", {"joint_state": {"name": [], "position": []},
                                               "endeffector_frame": "no_such_link"},
                 "src/ik_node.py _chain()", "an end effector that is not a link of the robot is a request error"),
                ("1 name, 2 positions", {"joint_state": {"name": ["shoulder"], "position": [0.1, 0.2]},
                                         "endeffector_frame": "tip"},
                 parse, "name and position must have the same length"),
                ('position "x" for a chain joint', {"joint_state": {"name": ["shoulder"], "position": ["x"]},
                                                    "endeffector_frame": "tip"},
                 parse, "a chain joint's position must be a number"),
                ("position true for a chain joint", {"joint_state": {"name": ["shoulder"], "position": [True]},
                                                     "endeffector_frame": "tip"},
                 parse, "true is not a number (in Python bool is an int subclass: exclude it)"),
                ("no endeffector_frame", {"joint_state": {"name": [], "position": []}},
                 "src/ik_node.py _endeffector()", "endeffector_frame is required"),
                ("args is a list", [1, 2, 3], "src/ik_node.py IKNode._run()", "args must be an object"),
            ]
            for label, req, where, why in cases:
                expect_error(report, ros, label, "/ik/robot_jacobian", req, version, where, why)
            ignored = {"joint_state": {"name": ["tip_mount", "nope"], "position": ["junk", 1]},
                       "endeffector_frame": "tip"}
            reply = call(report, ros, "names off the chain are ignored", "/ik/robot_jacobian", ignored)
            if reply is not None:
                report.check("names off the chain are ignored", reply.get("result") is True,
                             f"result={reply.get('result')}, status={reply.get('status')!r}"[:60], "result=true",
                             where=parse, why="only the chain's movable joints are read; other names (fixed joints, "
                                              "unknown names) are ignored even with non-number positions")
            reply = call(report, ros, "a good request still works", "/ik/robot_jacobian", PROBE)
            if reply is not None:
                names = reply["values"].get("joint_names")
                report.check("a good request still works", reply.get("result") is True and names == ["shoulder", "elbow"],
                             f"result={reply.get('result')}, joint_names={names}", "result=true, [shoulder, elbow]",
                             where="src/ik_node.py IKNode._run()",
                             why="an error must not break the node: later requests must still be answered")
    report.finish()


def test_invalid_description_rejected_then_next_valid_picked_up():
    report = Report("an invalid robot_description is rejected (with its version); the next valid one is used")
    with ikcheck.runtime() as ros:
        reply = call(report, ros, "set_param invalid XML", "/param_server/set_param",
                     {"name": "robot_description", "value": "<robot><link name='a'/><joint"})
        if reply is not None and reply.get("result") is True:
            bad_version = reply["values"]["version"]
            r = call(report, ros, "request with the invalid description", "/ik/robot_jacobian", PROBE)
            if r is not None:
                dv = r["values"].get("description_version")
                report.check("request with the invalid description", r.get("result") is False and bool(r.get("status")),
                             f"result={r.get('result')}, status={r.get('status')!r}"[:60], "result=false + a status",
                             where="src/ik_node.py RobotCache._load()",
                             why="a description that does not parse is a request error, not a crash or a stale robot")
                report.check("its description_version", dv == bad_version, dv, bad_version,
                             where="src/ik_node.py RobotCache.current()",
                             why="the error reply reports the version of the INVALID description it rejected")
        good_version, r = load_robot(ros, report, TWO_LINK, "tip", "the next valid description")
        if good_version and r is not None:
            report.check("works again after the valid one", r.get("result") is True,
                         f"result={r.get('result')}, status={r.get('status')!r}"[:60], "result=true",
                         where="src/ik_node.py RobotCache.current()",
                         why="a later valid version replaces the rejected one; do not cache the failure forever")
    report.finish()


def test_description_over_64_kib():
    report = Report("a 200+ KB robot_description (3000 fixed links past the tip) round-trips")
    n = 3000
    links = "".join(f'<link name="f{i}"/>' for i in range(n))
    joints = "".join(
        f'<joint name="fj{i}" type="fixed"><parent link="{"tip" if i == 0 else f"f{i - 1}"}"/>'
        f'<child link="f{i}"/><origin xyz="0.001 0 0"/></joint>' for i in range(n))
    big = TWO_LINK.replace("</robot>", links + joints + "</robot>")
    report.check("test setup: size", len(big) > 200_000, len(big), "> 200000")
    with ikcheck.runtime() as ros:
        version, reply = load_robot(ros, report, big, f"f{n - 1}", f"{len(big) // 1024} KiB robot")
        if version and reply is not None:
            names = reply["values"].get("joint_names")
            report.check("end effector 3000 fixed joints deep", reply.get("result") is True and names == ["shoulder", "elbow"],
                         f"result={reply.get('result')}, joint_names={names}", "result=true, [shoulder, elbow]",
                         where="src/connection.py _read_loop() / src/ik/jacobian.py ChainIndex.chain_to()",
                         why="messages up to 1 MiB must pass whole, and the chain walk must handle deep fixed chains "
                             "(no recursion limit)")
    report.finish()
