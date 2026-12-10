"""Offline Jacobian checks: no runtime needed (`make unit`).

Expected rows come from FK and the row formula written independently in
ikcheck.py, and every wrong row is matched against the rows common bugs
produce, so a failure names its likely cause.
"""

from __future__ import annotations

import math
import random
import threading

import ikcheck
from ikcheck import Report, close, first_match, fmt, jacobian_row_candidates, pos_of, ref_chain_fk, rot_of

from fk.urdf import parse_robot_description  # noqa: E402
from ik.jacobian import ChainIndex, MalformedTreeError, UnknownLinkError, chain_fk, jacobian  # noqa: E402

TWO_LINK = """<robot name="two_link">
  <link name="base"/><link name="upper"/><link name="fore"/><link name="tip"/>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="tip_mount" type="fixed"><parent link="fore"/><child link="tip"/>
    <origin xyz="1 0 0"/></joint>
</robot>"""

# Rotated origins, a non-unit revolute axis, a prismatic axis "2 0 0" under a
# rotated origin, a continuous joint, a fixed joint mid-chain, a branch, and
# an end effector behind a fixed joint.
SPATIAL = """<robot name="spatial">
  <link name="base"/><link name="a"/><link name="b"/><link name="c"/><link name="d"/>
  <link name="e"/><link name="tool"/><link name="side"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="a"/>
    <origin xyz="0.1 -0.2 0.3" rpy="0.3 -0.2 0.5"/><axis xyz="0 0 3"/>
    <limit lower="-3" upper="3"/></joint>
  <joint name="branch" type="revolute"><parent link="a"/><child link="side"/>
    <origin xyz="0 1 0"/><axis xyz="1 0 0"/><limit lower="-1" upper="1"/></joint>
  <joint name="slide" type="prismatic"><parent link="a"/><child link="b"/>
    <origin xyz="0.5 0 0" rpy="0 0.7 1.1"/><axis xyz="2 0 0"/>
    <limit lower="-1" upper="1"/></joint>
  <joint name="mid_fixed" type="fixed"><parent link="b"/><child link="c"/>
    <origin xyz="0 0.25 0.1" rpy="1.2 0 -0.4"/></joint>
  <joint name="j3" type="continuous"><parent link="c"/><child link="d"/>
    <origin xyz="0.3 0 0" rpy="0 0 0.9"/><axis xyz="1 1 0"/></joint>
  <joint name="j4" type="revolute"><parent link="d"/><child link="e"/>
    <origin xyz="0 0 0.4" rpy="-0.6 0.2 0"/><axis xyz="0 -1 0.5"/>
    <limit lower="-2" upper="2"/></joint>
  <joint name="tool_mount" type="fixed"><parent link="e"/><child link="tool"/>
    <origin xyz="0.2 0.1 -0.05" rpy="0.1 0.2 0.3"/></joint>
</robot>"""


def long_chain(n: int, seed: int = 7) -> str:
    rng = random.Random(seed)
    parts = ['<robot name="long">', '<link name="l0"/>']
    for i in range(n):
        parts.append(f'<link name="l{i + 1}"/>')
        xyz = " ".join(f"{rng.uniform(-0.5, 0.5):.3f}" for _ in range(3))
        rpy = " ".join(f"{rng.uniform(-1.5, 1.5):.3f}" for _ in range(3))
        axis = " ".join(f"{rng.uniform(-1, 1):.3f}" for _ in range(3))
        jtype = "prismatic" if i % 4 == 2 else "revolute"
        parts.append(
            f'<joint name="q{i}" type="{jtype}"><parent link="l{i}"/><child link="l{i + 1}"/>'
            f'<origin xyz="{xyz}" rpy="{rpy}"/><axis xyz="{axis}"/>'
            f'<limit lower="-3" upper="3"/></joint>')
    parts.append("</robot>")
    return "".join(parts)


ROW_WHERE = "src/ik/jacobian.py jacobian_row()"
FK_WHERE = "src/ik/jacobian.py chain_fk() / origin_matrix() / motion_matrix()"


def check_fk(report, label, chain, q, fk):
    """src's end-effector pose against the independent FK, naming FK bugs."""
    _, T_ref, _ = ref_chain_fk(chain, q)
    got_p, got_R = list(fk.p_e), rot_of(fk.T_e)
    ok = close(got_p, pos_of(T_ref)) and close(got_R, rot_of(T_ref))
    why = "the end-effector pose from chain_fk differs from an independent FK of the same chain"
    if not ok:
        for variant, kw in (("origin rpy applied as Rx·Ry·Rz; URDF is Rz(yaw)·Ry(pitch)·Rx(roll)", {"rpy_order": "xyz"}),
                            ("prismatic axis normalized in FK; it must translate by q · axis AS WRITTEN",
                             {"normalize_prismatic": True})):
            _, T_bad, _ = ref_chain_fk(chain, q, **kw)
            if close(got_p, pos_of(T_bad)) and close(got_R, rot_of(T_bad)):
                why = variant
                break
    report.check(f"{label}: FK p_e", ok, got_p, pos_of(T_ref), note="" if ok else why, where=FK_WHERE, why=why)
    return ok


def check_rows(report, label, chain, q, fk, rows):
    """Every row against the independent formula; a wrong row names its likely bug."""
    frames, T_ref, parents = ref_chain_fk(chain, q)
    movable = [j for j in chain if j.movable]
    names = [j.name for j in fk.joints]
    report.check(f"{label}: joint order", names == [j.name for j in movable], names, [j.name for j in movable],
                 where="src/ik/jacobian.py chain_fk()",
                 why="fk.joints must be the chain's movable joints only (skip fixed), root first")
    if not isinstance(rows, list) or len(rows) != len(movable):
        report.check(f"{label}: row count", False, len(rows) if isinstance(rows, list) else rows, len(movable),
                     where="src/ik/jacobian.py jacobian()", why="one row per movable joint, in fk.joints order")
        return
    p_e = pos_of(T_ref)
    for i, (j, row) in enumerate(zip(movable, rows)):
        cands = jacobian_row_candidates(j, frames[i], p_e, parents[i])
        want = cands["correct"]
        if close(row, want):
            report.check(f"{label}: {j.name} ({j.type})", True, row, want)
            continue
        cause = first_match(row, {k: v for k, v in cands.items() if k != "correct"})
        where = ROW_WHERE
        if cause is None and i < len(fk.frames):
            own = jacobian_row_candidates(j, fk.frames[i], list(fk.p_e))["correct"]
            if close(row, own):
                cause = ("the row formula is right for the frames it was given, but chain_fk's frame for this joint "
                         "(after its <origin>, before its motion) or p_e is wrong")
                where = FK_WHERE
        if cause is None:
            lin_ok, ang_ok = close(row[:3], want[:3]), close(row[3:], want[3:])
            cause = ("linear part wrong, angular right: check p_i = translation_of(T_i), p_e, and ẑ × (p_e − p_i)"
                     if ang_ok else "angular part wrong" + ("" if lin_ok else " (and linear)") +
                     ": revolute ẑ = R_i·a/‖a‖ with R_i = rotation_of(T_i); prismatic angular part is 0")
        report.check(f"{label}: {j.name} ({j.type})", False, row, want, note=cause, where=where, why=cause)


def jacobian_case(report, label, chain, q):
    ok, fk = report.attempt(f"{label}: chain_fk", chain_fk, chain, q, where=FK_WHERE, why="chain_fk raised")
    if not ok:
        return
    check_fk(report, label, chain, q, fk)
    ok, rows = report.attempt(f"{label}: jacobian", jacobian, fk, where=ROW_WHERE, why="jacobian()/jacobian_row() raised")
    if ok:
        check_rows(report, label, chain, q, fk, rows)


def _chain(urdf, link):
    return ChainIndex(parse_robot_description(urdf)).chain_to(link)


def test_two_link_worked_example():
    report = Report("the spec's two-link worked example (spec/IK_API.md)")
    chain = _chain(TWO_LINK, "tip")
    for label, q, want in (("q=(0, π/2)", {"shoulder": 0.0, "elbow": math.pi / 2},
                            [[-1, 1, 0, 0, 0, 1], [-1, 0, 0, 0, 0, 1]]),
                           ("q=(0, 0)", {"shoulder": 0.0, "elbow": 0.0}, [[0, 2, 0, 0, 0, 1], [0, 1, 0, 0, 0, 1]])):
        ok, fk = report.attempt(f"{label}: chain_fk", chain_fk, chain, q, where=FK_WHERE)
        if ok:
            check_fk(report, label, chain, q, fk)
            ok, rows = report.attempt(f"{label}: jacobian", jacobian, fk, where=ROW_WHERE)
            if ok and isinstance(rows, list) and len(rows) == 2 and all(close(g, e) for g, e in zip(rows, want)):
                for name, got, exp in zip(("shoulder", "elbow"), rows, want):
                    report.check(f"{label}: {name} row", True, got, exp)
            elif ok:
                check_rows(report, label, chain, q, fk, rows)
    report.finish()


def test_spatial_chain_order_skips_branch_and_fixed():
    report = Report("chains: root-first order, branches and fixed joints excluded")
    index = ChainIndex(parse_robot_description(SPATIAL))
    where = "src/ik/jacobian.py ChainIndex.chain_to()"
    for link, want_all, want_movable in (("tool", ["j1", "slide", "mid_fixed", "j3", "j4", "tool_mount"], ["j1", "slide", "j3", "j4"]),
                                         ("side", ["j1", "branch"], ["j1", "branch"]),
                                         ("base", [], [])):
        ok, chain = report.attempt(f"chain_to({link!r})", index.chain_to, link, where=where)
        if not ok:
            continue
        got = [j.name for j in chain]
        why = ("the chain is leaf-first: walk up from the link, then reverse" if got == want_all[::-1] and got != want_all
               else "the chain must be exactly the joints on the path root -> link (other branches excluded)")
        report.check(f"chain_to({link!r}) joints", got == want_all, got, want_all, where=where, why=why)
        ok, fk = report.attempt(f"chain_fk to {link!r}", chain_fk, chain, {}, where=FK_WHERE)
        if ok:
            report.check(f"movable joints to {link!r}", [j.name for j in fk.joints] == want_movable,
                         [j.name for j in fk.joints], want_movable, where="src/ik/jacobian.py chain_fk()",
                         why="only revolute, continuous and prismatic joints get a row (joint.movable)")
    try:
        index.chain_to("no_such_link")
        report.check("unknown link", False, "no error", "UnknownLinkError", where=where,
                     why="a link that is not in robot.links must raise UnknownLinkError")
    except UnknownLinkError:
        report.check("unknown link", True, "UnknownLinkError", "UnknownLinkError")
    except Exception as exc:  # noqa: BLE001
        report.check("unknown link", False, type(exc).__name__, "UnknownLinkError", note=ikcheck.located(exc), where=where)
    cyclic = ('<robot name="cyc"><link name="root"/><link name="a"/><link name="b"/><link name="c"/>'
              '<joint name="ra" type="fixed"><parent link="root"/><child link="a"/></joint>'
              '<joint name="bc" type="fixed"><parent link="b"/><child link="c"/></joint>'
              '<joint name="cb" type="fixed"><parent link="c"/><child link="b"/></joint></robot>')
    box = {}
    worker = threading.Thread(target=lambda: box.setdefault("r", _try(ChainIndex(parse_robot_description(cyclic)).chain_to, "b")),
                              daemon=True)
    worker.start()
    worker.join(2)
    report.check("a cycle does not hang", not worker.is_alive() and isinstance(box.get("r"), MalformedTreeError),
                 "still running after 2 s" if worker.is_alive() else type(box.get("r")).__name__, "MalformedTreeError",
                 where=where, why="bound the walk (len(chain) > len(joints)) and raise MalformedTreeError")
    report.finish()


def _try(fn, *args):
    try:
        return fn(*args)
    except Exception as exc:  # noqa: BLE001
        return exc


def test_spatial_matches_finite_differences():
    report = Report("spatial chain: rotated origins, axis 0 0 3, prismatic axis 2 0 0, fixed joint mid-chain")
    chain = _chain(SPATIAL, "tool")
    for k, q in enumerate(({}, {"j1": 0.4, "slide": -0.3, "j3": 2.5, "j4": -1.1},
                           {"j1": 5.0, "slide": 1.7, "j3": -7.0, "j4": 3.0})):
        jacobian_case(report, f"cfg{k}" + (" (past limits)" if k == 2 else ""), chain, q)
    report.finish()


def test_long_chain_matches_finite_differences():
    report = Report("a 9-joint chain (revolute + prismatic, random origins and axes)")
    chain = _chain(long_chain(9), "l9")
    rng = random.Random(3)
    jacobian_case(report, "9 joints", chain, {f"q{i}": rng.uniform(-2, 2) for i in range(9)})
    report.finish()
