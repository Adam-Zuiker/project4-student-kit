"""Example test: the Jacobian of the spec's worked two-link arm.

Copy this file to tests/test_<your name>.py to start a new test, then change
the robot, the request and the checks. Run it with `make test` while `make run`
is running in another terminal. See tests/README.md for the rules.

It reports through tests/ikcheck.py: report.check(case, ok, got, expected,
where=..., why=...) records one case, and report.finish() prints the table of
every case plus WHERE TO LOOK, and fails the test if any case failed.
"""

import math

import ikcheck
from ikcheck import Report, call, close, load_robot

URDF = """<robot name="two_link">
  <link name="base"/><link name="upper"/><link name="fore"/><link name="tip"/>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="tip_mount" type="fixed"><parent link="fore"/><child link="tip"/>
    <origin xyz="1 0 0"/></joint>
</robot>
"""
REQUEST = {"joint_state": {"name": ["shoulder", "elbow"], "position": [0.0, math.pi / 2]}, "endeffector_frame": "tip"}
EXPECTED = [[-1, 1, 0, 0, 0, 1], [-1, 0, 0, 0, 0, 1]]

report = Report("/ik/robot_jacobian on the spec's worked example, q = (0, π/2)")
with ikcheck.runtime() as ros:
    version, _ = load_robot(ros, report, URDF, "tip", "two-link")
    reply = call(report, ros, "robot_jacobian", "/ik/robot_jacobian", REQUEST) if version else None
if reply is not None:
    v = reply["values"]
    report.check("result", reply.get("result") is True, f"result={reply.get('result')}, status={reply.get('status')!r}",
                 "result=true", where="src/ik_node.py IKNode._jacobian_body()", why="a valid request must succeed")
    report.check("joint_names", v.get("joint_names") == ["shoulder", "elbow"], v.get("joint_names"),
                 ["shoulder", "elbow"], where="src/ik/jacobian.py ChainIndex.chain_to()",
                 why="the chain's movable joints, root first")
    rows = v.get("jacobian") or []
    for k, (name, want) in enumerate(zip(("shoulder", "elbow"), EXPECTED)):
        got = rows[k] if k < len(rows) else "missing"
        report.check(f"{name} row", close(got, want), got, want, where="src/ik/jacobian.py jacobian_row()",
                     why="revolute row = [ẑ × (p_e − p_i) ; ẑ] (see test_jacobian_math for a detailed diagnosis)")
report.finish()
