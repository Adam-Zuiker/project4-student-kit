"""Offline checks of ik/linalg.solve_linear (no runtime needed)."""

from __future__ import annotations

import copy
import random

import ikcheck
from ikcheck import Report, close, first_match, fmt, ref_solve_variants

from ik.linalg import PIVOT_EPS, SingularMatrixError, matvec, solve_linear

WHERE = "src/ik/linalg.py solve_linear()"


def _residual(A, x, b):
    try:
        return max(abs(r - bi) for r, bi in zip(matvec(A, x), b))
    except Exception:  # noqa: BLE001
        return float("inf")


def _likely(A, b, got):
    """Name the bug whose output `got` matches, if any."""
    variants = ref_solve_variants(A, b)
    variants.pop("correct")
    return first_match(got, variants, tol=1e-9)


def solve_case(report, label, A, b, tol=1e-9, why=None):
    """Solve A·x = b with src; record whether x is right, and why not."""
    ok, x = report.attempt(label, solve_linear, A, b, where=WHERE,
                           why="it raised on a solvable system: check the pivot search and the row swap")
    if not ok:
        return None
    want = ref_solve_variants(A, b)["correct"]
    if not isinstance(x, list) or len(x) != len(b):
        report.check(label, False, x, want, note=f"expected a list of {len(b)} numbers",
                     where=WHERE, why="return x, one number per row")
        return x
    res = _residual(A, x, b)
    if res < tol:
        report.check(label, True, x, want)
        return x
    cause = _likely(A, b, x)
    report.check(label, False, x, want, note=f"residual |A·x − b| = {fmt(res, 3)}" + (f"; {cause}" if cause else ""),
                 where=WHERE,
                 why=cause or why or "x does not solve A·x = b: check the elimination factor M[r][k]/M[k][k], that the "
                                     "update runs over columns k..n (b included), and back substitution")
    return x


PARTIAL = ("partial pivoting: in column k, swap up the row (k or below) with the largest |M[r][k]|; "
           "dividing by a 1e-14 pivot instead loses precision")


def test_needs_pivoting_and_leaves_inputs_alone():
    report = Report("solve_linear: pivoting and input safety")
    A = [[0.0, 2.0, 1.0], [1.0, -1.0, 0.0], [3.0, 0.0, -2.0]]
    b = [3.0, 0.0, 1.0]
    A0, b0 = copy.deepcopy(A), list(b)
    solve_case(report, "A[0][0] = 0 (needs a row swap)", A, b)
    report.check("A left unchanged", A == A0, A, A0, where=WHERE,
                 why="work on the private copy M, never on A itself")
    report.check("b left unchanged", b == b0, b, b0, where=WHERE,
                 why="work on the private copy M, never on b itself")
    solve_case(report, "pivot 1e-14 vs 1 (needs |value| pivoting)", [[1e-14, 1.0], [1.0, 1.0]], [1.0, 2.0], why=PARTIAL)
    solve_case(report, "pivot 1e-14 vs −1 (picks by |value|, not value)", [[1e-14, 1.0], [-1.0, 1.0]], [1.0, 0.0],
               why="compare abs(M[r][k]): a pivot of −1 beats 1e-14; " + PARTIAL)
    solve_case(report, "swap needed at the 2nd column", [[2.0, 1.0, 1.0], [4.0, 2.0, 3.0], [1.0, 3.0, 2.0]],
               [1.0, 2.0, 3.0])
    report.finish()


def test_random_systems_up_to_6x6():
    report = Report("solve_linear: random well-conditioned systems, 1×1 to 9×9")
    rng = random.Random(11)
    for n in (1, 2, 3, 6, 9):
        worst, worst_case, crashed = 0.0, None, False
        for t in range(20):
            A = [[rng.uniform(-2, 2) for _ in range(n)] for _ in range(n)]
            for i in range(n):
                A[i][i] += 3.0
            b = [rng.uniform(-5, 5) for _ in range(n)]
            try:
                x = solve_linear(A, b)
            except Exception as exc:  # noqa: BLE001
                report.crashed(f"{n}×{n} system #{t}", exc, where=WHERE)
                crashed = True
                break
            res = _residual(A, x, b) if isinstance(x, list) and len(x) == n else float("inf")
            if res > worst or worst_case is None:
                worst, worst_case = res, (A, b, x)
        if crashed:
            continue
        A, b, x = worst_case
        if worst < 1e-9:
            report.check(f"{n}×{n}: 20 systems, worst residual", True, fmt(worst, 3), "< 1e-9")
        else:
            cause = _likely(A, b, x)
            report.check(f"{n}×{n}: 20 systems, worst residual", False, fmt(worst, 3), "< 1e-9",
                         note=(cause or f"e.g. b={fmt(b, 3)} gave x={fmt(x, 3)}"), where=WHERE,
                         why=cause or "x does not solve A·x = b: check the elimination update (columns k..n, b "
                                      "included) and the back substitution")
    report.finish()


def test_singular_raises():
    report = Report(f"solve_linear: singular systems raise SingularMatrixError (pivot < PIVOT_EPS = {PIVOT_EPS:g})")
    cases = [
        ("last", "planar J·Jᵀ: last column all zero", [[2.0, 1.0, 0.0], [1.0, 1.0, 0.0], [0.0, 0.0, 0.0]],
         [1.0, 1.0, 1.0]),
        ("first", "first column all zero", [[0.0, 1.0], [0.0, 2.0]], [1.0, 1.0]),
        ("near", "rows equal up to 1e-15", [[1.0, 1.0], [1.0, 1.0 + 1e-15]], [1.0, 2.0]),
        ("after", "rank 2 of 3 (row 3 = row 1 + row 2)", [[1.0, 2.0, 3.0], [0.5, -1.0, 2.0], [1.5, 1.0, 5.0]],
         [1.0, 2.0, 3.0]),
    ]
    failed = set()
    for key, label, A, b in cases:
        try:
            x = solve_linear(A, b)
        except SingularMatrixError:
            report.check(label, True, "SingularMatrixError", "SingularMatrixError")
            continue
        except Exception as exc:  # noqa: BLE001
            report.check(label, False, type(exc).__name__, "SingularMatrixError", note=ikcheck.located(exc))
        else:
            report.check(label, False, f"returned {fmt(x, 3)}", "SingularMatrixError")
        failed.add(key)
    if failed:
        if "last" in failed:
            why = ("the pivot check never ran on the LAST column (every failing case is singular only there): "
                   "loop over all n columns")
        elif failed & {"near", "after"} and "first" not in failed:
            why = "compare abs(pivot) < PIVOT_EPS, not pivot == 0: rounding leaves ~1e-16 where exact math gives 0"
        else:
            why = "before dividing, check the best pivot of EVERY column"
        report.hint(WHERE, "raise SingularMatrixError when the best |pivot| < PIVOT_EPS; " + why)
    ok, x = report.attempt("tiny but usable pivots (1e-9·I)", solve_linear, [[1e-9, 0.0], [0.0, 1e-9]], [1e-9, 2e-9],
                           where=WHERE, why="only pivots below PIVOT_EPS (1e-12) are singular; 1e-9 must still solve")
    if ok:
        report.check("tiny but usable pivots (1e-9·I)", close(x, [1.0, 2.0], 1e-6), x, [1.0, 2.0], where=WHERE,
                     why="only pivots below PIVOT_EPS (1e-12) are singular; 1e-9 must still solve")
    report.finish()
