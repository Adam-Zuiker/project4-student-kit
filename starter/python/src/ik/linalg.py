"""ik/linalg.py — The little dense linear algebra IK needs, by hand (the
course image has no numpy/BLAS/LAPACK).

Matrices are row-major nested lists, `M[row][col]`; vectors are flat lists.
Sizes here are tiny (3×3 or 6×6 for the J·Jᵀ form), so clarity beats speed.
"""

from __future__ import annotations

from typing import List, Sequence

Matrix = List[List[float]]
Vector = List[float]

# A pivot smaller than this (in absolute value) means the system is singular
# for our purposes: e.g. the undamped pseudoinverse of a planar arm.
PIVOT_EPS = 1e-12


class SingularMatrixError(ArithmeticError):
    """`solve_linear` found no usable pivot: the system has no unique solution."""


def transpose(A: Sequence[Sequence[float]]) -> Matrix:
    return [[A[r][c] for r in range(len(A))] for c in range(len(A[0]))] if A else []


def matmul(A: Sequence[Sequence[float]], B: Sequence[Sequence[float]]) -> Matrix:
    """(m×k)·(k×n) -> m×n."""
    Bt = transpose(B)
    return [[sum(a * b for a, b in zip(row, col)) for col in Bt] for row in A]


def matvec(A: Sequence[Sequence[float]], x: Sequence[float]) -> Vector:
    """(m×n)·(n) -> m."""
    return [sum(a * b for a, b in zip(row, x)) for row in A]


def identity(n: int) -> Matrix:
    return [[1.0 if r == c else 0.0 for c in range(n)] for r in range(n)]


def add_scaled_identity(A: Sequence[Sequence[float]], s: float) -> Matrix:
    """A + s·I, for a square A (a new matrix; A is not modified)."""
    return [[A[r][c] + (s if r == c else 0.0) for c in range(len(A))] for r in range(len(A))]


def solve_linear(A: Sequence[Sequence[float]], b: Sequence[float]) -> Vector:
    """Solve the square system `A·x = b` by Gaussian elimination with partial
    pivoting. Neither `A` nor `b` is modified. Raises `SingularMatrixError`
    if some column has no pivot with |value| >= PIVOT_EPS.
    """
    n = len(A)
    m = len(A[0])
    # Augmented matrix [A | b], as a private float copy we are free to mutate.
    M = [[float(v) for v in A[r]] + [float(b[r])] for r in range(n)]

    # --- Forward elimination: make M upper-triangular -----------------------
    for col in range(0, m):
        # find row in column with max elem magnitude
        max_val_row = col
        for row in range(col + 1, n):
            if abs(M[row][col]) > abs(M[max_val_row][col]):
                max_val_row = row
        if abs(M[max_val_row][col]) < PIVOT_EPS:
            raise SingularMatrixError

        # swap rows
        M[col], M[max_val_row] = M[max_val_row], M[col]

        # elimination
        for row in range(col + 1, n):
            elimination_factor = M[row][col] / M[col][col]
            if elimination_factor:
                for row_elem in range(col, m + 1):
                    M[row][row_elem] -= elimination_factor * M[col][row_elem]

    # --- Back substitution: M is now upper-triangular -----------------------
    x = [0.0] * n
    for r in reversed(range(n)):
        s = M[r][n] - sum(M[r][c] * x[c] for c in range(r + 1, n))
        x[r] = s / M[r][r]
    return x
