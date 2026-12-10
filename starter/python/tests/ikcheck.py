"""Shared reporting and reference math for the Project 4 tests.

A test builds a Report, records every case it checks with report.check(...),
and ends with report.finish(). On failure finish() prints

    FAILED <test>: N of M checks failed
    a table of every case (ok / FAIL, got, expected)
    WHERE TO LOOK: the function and the part of it to check

and exits with status 1 (no traceback). WHERE TO LOOK is printed last because
run_tests.py shows only the last 60 lines of a failing test. An exception in
src/ is recorded as a failed case with its location, and the test goes on.

The reference math here (FK, Jacobian candidates, linear-solve variants) is
written independently of src/, so a bug in src/ cannot also corrupt the
expected values. Not a test itself: its name does not start with test_.
"""

from __future__ import annotations

import math
import os
import socket
import sys
import traceback

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SRC_DIR = os.path.normpath(os.path.join(TESTS_DIR, "..", "src"))
if SRC_DIR not in sys.path:
    sys.path.insert(0, SRC_DIR)

TOL = 1e-4
MAX_TABLE_LINES = 38


# ---------------------------------------------------------------------------
# Formatting
# ---------------------------------------------------------------------------


def fmt(x, digits=4):
    if isinstance(x, bool) or x is None:
        return str(x)
    if isinstance(x, float):
        if math.isnan(x) or math.isinf(x):
            return str(x)
        return f"{x:.{digits}f}".rstrip("0").rstrip(".") if abs(x) < 1e6 else f"{x:.3e}"
    if isinstance(x, int):
        return str(x)
    if isinstance(x, dict):
        return "{" + ", ".join(f"{k}: {fmt(v, digits)}" for k, v in x.items()) + "}"
    if isinstance(x, (list, tuple)):
        return "[" + ", ".join(fmt(v, digits) for v in x) + "]"
    return str(x)


def located(exc: BaseException) -> str:
    """`Type: message (at src/file.py line N, in function())`, pointing at the
    deepest frame inside src/ (or the deepest frame at all)."""
    frames = traceback.extract_tb(exc.__traceback__)
    in_src = [f for f in frames if os.path.normpath(f.filename).startswith(SRC_DIR)]
    frame = (in_src or frames or [None])[-1]
    text = f"{type(exc).__name__}: {exc}"
    if frame is not None:
        name = os.path.relpath(frame.filename, os.path.join(SRC_DIR, ".."))
        text += f" (at {name} line {frame.lineno}, in {frame.name}())"
    return text


def max_abs_diff(a, b) -> float:
    if isinstance(a, dict) or isinstance(b, dict):
        if not isinstance(a, dict) or not isinstance(b, dict) or set(a) != set(b):
            return math.inf
        return max([max_abs_diff(a[k], b[k]) for k in a] + [0.0])
    if isinstance(a, (list, tuple)) or isinstance(b, (list, tuple)):
        if not isinstance(a, (list, tuple)) or not isinstance(b, (list, tuple)) or len(a) != len(b):
            return math.inf
        return max([max_abs_diff(x, y) for x, y in zip(a, b)] + [0.0])
    try:
        d = abs(float(a) - float(b))
    except (TypeError, ValueError):
        return math.inf
    return math.inf if math.isnan(d) else d


def close(a, b, tol=TOL) -> bool:
    return max_abs_diff(a, b) <= tol


def first_match(got, candidates: dict, tol=TOL):
    """Name of the first candidate (in insertion order) that `got` equals."""
    for name, value in candidates.items():
        if value is not None and close(got, value, tol):
            return name
    return None


# ---------------------------------------------------------------------------
# The report
# ---------------------------------------------------------------------------


class Report:
    def __init__(self, title: str) -> None:
        self.title = title
        self.rows = []      # (ok, case, got, want, note)
        self.hints = []     # (where, why), in order, without duplicates

    def check(self, case, ok, got="", want="", note="", where=None, why=None) -> bool:
        ok = bool(ok)
        self.rows.append((ok, str(case), got if isinstance(got, str) else fmt(got),
                          want if isinstance(want, str) else fmt(want), note))
        if not ok and where:
            self.hint(where, why or note)
        return ok

    def hint(self, where, why) -> None:
        if (where, why) not in self.hints:
            self.hints.append((where, why))

    def crashed(self, case, exc, where=None, why=None) -> None:
        text = located(exc)
        self.check(case, False, "raised", "a value", note=text, where=where, why=why or text)

    def attempt(self, case, fn, *args, where=None, why=None, **kwargs):
        """Run fn; on an exception record a failed case and return (False, None)."""
        try:
            return True, fn(*args, **kwargs)
        except SystemExit:
            raise
        except Exception as exc:  # noqa: BLE001 - every crash is a finding
            self.crashed(case, exc, where, why)
            return False, None

    @property
    def failures(self):
        return [r for r in self.rows if not r[0]]

    def _table(self) -> list:
        fails = [r for r in self.rows if not r[0]]
        oks = [r for r in self.rows if r[0]]
        budget = MAX_TABLE_LINES - 2
        shown_fails = []
        last_note = None
        for r in fails:
            need = 1 + (1 if r[4] and r[4] != last_note else 0)
            if budget - need < 0:
                break
            shown_fails.append(r)
            budget -= need
            last_note = r[4] or last_note
        shown_oks = oks[:max(0, budget)]
        shown = set(map(id, shown_fails + shown_oks))
        order = [r for r in self.rows if id(r) in shown]
        w_case = min(max([len(r[1]) for r in order] + [4]), 52)
        w_got = min(max([len(r[2]) for r in order] + [3]), 30)
        lines = [f"       {'case':<{w_case}}  {'got':<{w_got}}  expected"]
        last_note = None
        for ok, case, got, want, note in order:
            lines.append(f"  {'ok  ' if ok else 'FAIL'} {case[:w_case]:<{w_case}}  {got[:w_got]:<{w_got}}  {want[:36]}")
            if note and not ok and note != last_note:
                lines.append(f"       -> {note[:110]}")
                last_note = note
        hidden_ok = len(oks) - len(shown_oks)
        hidden_fail = len(fails) - len(shown_fails)
        if hidden_ok or hidden_fail:
            lines.append(f"       ({hidden_fail} more FAIL and {hidden_ok} more ok rows not shown)")
        return lines

    def finish(self) -> None:
        fails = self.failures
        if not fails:
            print(f"ok {self.title}: all {len(self.rows)} checks passed")
            return
        print(f"FAILED {self.title}: {len(fails)} of {len(self.rows)} checks failed")
        for line in self._table():
            print(line)
        if self.hints:
            print("WHERE TO LOOK:")
            for where, why in self.hints[:5]:
                print(f"  * {where}: {why}"[:230])
        sys.stdout.flush()
        raise SystemExit(1)


# ---------------------------------------------------------------------------
# The runtime
# ---------------------------------------------------------------------------


def runtime():
    """A connected Rosbridge, or a clear message and exit when nothing listens."""
    from rosbridge_client import Rosbridge
    try:
        socket.create_connection(("127.0.0.1", 9095), timeout=1).close()
    except OSError:
        print("FAILED: nothing is listening on 127.0.0.1:9095.")
        print("WHERE TO LOOK:")
        print("  * Start `make run` in another terminal, then run `make test` again. "
              "If `make run` is running, it crashed or bound another port: check its output.")
        raise SystemExit(1)
    return Rosbridge()


def call(report, ros, label, service, args, timeout=10.0):
    """call_service, or None with a recorded failure when no reply comes."""
    try:
        reply = ros.call_service(service, args, timeout=timeout)
    except (TimeoutError, ConnectionError, OSError) as exc:
        report.check(label, False, f"no reply ({type(exc).__name__})", "a service_response",
                     where=f"src/ik_node.py (service {service})",
                     why="no reply came: look for an exception in the `make run` terminal, and check that "
                         "register() registers this service and that IKNode._run turns every exception into "
                         "a result=false reply")
        return None
    if not isinstance(reply.get("values"), dict):
        report.check(label, False, reply, "values: {...}", where="src/ik_node.py IKNode._run()",
                     why="every reply needs a values object (with description_version)")
        return None
    return reply


def load_robot(ros, report, urdf, probe_ee, what="robot"):
    """set_param robot_description, then wait (3 s) until /ik/robot_jacobian
    reports that version. Returns (version, last reply); version 0 on failure."""
    import time
    reply = call(report, ros, f"set_param {what}", "/param_server/set_param",
                 {"name": "robot_description", "value": urdf})
    if reply is None:
        return 0, None
    if not report.check(f"set_param {what}", reply.get("result") is True, reply.get("status") or reply.get("result"),
                        True, where="src/param_server.py set_param()",
                        why="set_param must store any value and return its new version"):
        return 0, reply
    version = reply["values"]["version"]
    probe = {"joint_state": {"name": [], "position": []}, "endeffector_frame": probe_ee}
    deadline = time.monotonic() + 3
    while True:
        r = call(report, ros, f"probe after loading {what}", "/ik/robot_jacobian", probe)
        if r is None:
            return 0, None
        dv = r["values"].get("description_version", 0)
        if isinstance(dv, int) and dv >= version:
            report.check(f"picked up {what} v{version}", True, f"v{dv}", f">= v{version}")
            return version, r
        if time.monotonic() > deadline:
            report.check(f"picked up {what} v{version}", False, f"v{dv} after 3 s", f">= v{version} within 2 s",
                         where="src/ik_node.py RobotCache.current()",
                         why="each request must get_param robot_description and reparse when the version changes; "
                             "every reply must carry values.description_version")
            return 0, r
        time.sleep(0.1)


# ---------------------------------------------------------------------------
# Independent reference math (row-major lists, no src/ code)
# ---------------------------------------------------------------------------


def mat_mul(A, B):
    return [[sum(A[r][k] * B[k][c] for k in range(len(B))) for c in range(len(B[0]))] for r in range(len(A))]


def mat_T(A):
    return [[A[r][c] for r in range(len(A))] for c in range(len(A[0]))]


def mat_vec(A, v):
    return [sum(a * b for a, b in zip(row, v)) for row in A]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return [x / n for x in v] if n else list(v)


def rpy_matrix(r, p, y, order="zyx"):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]
    Ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
    Rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]
    return mat_mul(Rz, mat_mul(Ry, Rx)) if order == "zyx" else mat_mul(Rx, mat_mul(Ry, Rz))


def axis_angle_matrix(axis, angle):
    x, y, z = unit(axis)
    c, s, C = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def homogeneous(R, t):
    return [R[0] + [t[0]], R[1] + [t[1]], R[2] + [t[2]], [0, 0, 0, 1]]


def rot_of(T):
    return [row[:3] for row in T[:3]]


def pos_of(T):
    return [T[0][3], T[1][3], T[2][3]]


def ref_chain_fk(chain, q, rpy_order="zyx", normalize_prismatic=False):
    """Independent FK along a chain of src Joint objects. Returns (frames,
    T_e, parent_frames): frames[i] is movable joint i's frame after its
    origin and before its motion; parent_frames[i] the frame before origin."""
    T = homogeneous([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0, 0, 0])
    frames, parents = [], []
    for j in chain:
        before = T
        T = mat_mul(T, homogeneous(rpy_matrix(*j.origin.rpy, order=rpy_order), list(j.origin.xyz)))
        if j.type in ("revolute", "continuous", "prismatic"):
            frames.append(T)
            parents.append(before)
            qi = q.get(j.name, 0.0)
            if j.type == "prismatic":
                a = unit(j.axis) if normalize_prismatic else list(j.axis)
                M = homogeneous([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [qi * a[0], qi * a[1], qi * a[2]])
            else:
                M = homogeneous(axis_angle_matrix(j.axis, qi), [0, 0, 0])
            T = mat_mul(T, M)
    return frames, T, parents


def jacobian_row_candidates(joint, T_i, p_e, T_parent=None):
    """The correct row and the rows that common bugs produce, by name."""
    R, p_i, a = rot_of(T_i), pos_of(T_i), list(joint.axis)
    Ra = mat_vec(R, a)
    z = unit(Ra)
    r = [p_e[k] - p_i[k] for k in range(3)]
    rev = cross(z, r) + z
    pri = Ra + [0.0, 0.0, 0.0]
    if joint.type == "prismatic":
        c = {"correct": pri,
             "prismatic axis normalized (it must be used AS WRITTEN)": unit(Ra) + [0.0, 0.0, 0.0],
             "axis not rotated into the root frame (R_i · a missing)": a + [0.0, 0.0, 0.0],
             "prismatic row built like a revolute row": rev,
             "linear and angular halves swapped": [0.0, 0.0, 0.0] + Ra}
    else:
        c = {"correct": rev,
             "linear part has the wrong sign: it is ẑ × (p_e − p_i), not ẑ × (p_i − p_e) or (p_e − p_i) × ẑ":
                 [-x for x in cross(z, r)] + z,
             "axis not rotated into the root frame (R_i · a missing)": cross(unit(a), r) + unit(a),
             "revolute axis not normalized (ẑ = R_i·a / ‖a‖)": cross(Ra, r) + Ra,
             "revolute row built like a prismatic row": Ra + [0.0, 0.0, 0.0],
             "linear and angular halves swapped": z + cross(z, r),
             "angular part missing": cross(z, r) + [0.0, 0.0, 0.0]}
        if T_parent is not None:
            pp = pos_of(T_parent)
            c["p_i is the parent link's origin, not the joint frame after its <origin>"] = \
                cross(z, [p_e[k] - pp[k] for k in range(3)]) + z
    return c


def ref_solve_variants(A, b):
    """Gaussian elimination as written correctly, and as common bugs write it."""
    def ge(pivot="abs", update_b=True, check_last=True):
        n = len(A)
        M = [list(map(float, A[r])) + [float(b[r])] for r in range(n)]
        cols = n if check_last else n - 1
        for k in range(cols):
            if pivot == "abs":
                p = max(range(k, n), key=lambda r: abs(M[r][k]))
            elif pivot == "signed":
                p = max(range(k, n), key=lambda r: M[r][k])
            else:
                p = k
            if abs(M[p][k]) < 1e-12:
                return None
            M[k], M[p] = M[p], M[k]
            for r in range(k + 1, n):
                f = M[r][k] / M[k][k]
                for c in range(k, n + (1 if update_b else 0)):
                    M[r][c] -= f * M[k][c]
        x = [0.0] * n
        for r in reversed(range(n)):
            if abs(M[r][r]) < 1e-300:
                return None
            x[r] = (M[r][n] - sum(M[r][c] * x[c] for c in range(r + 1, n))) / M[r][r]
        return x
    return {"correct": ge(),
            "the b column is not eliminated (the inner loop must run through column n, the augmented b)": ge(update_b=False),
            "no row swap: the pivot is always the diagonal entry": ge(pivot="none"),
            "the pivot is the largest VALUE, not the largest |value|": ge(pivot="signed")}
