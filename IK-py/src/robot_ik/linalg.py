import math

JACOBI_SWEEPS = 64
RELATIVE_EIGEN_FLOOR = 1e-12


def dot(a, b):
    total = 0.0
    for x, y in zip(a, b):
        total += x * y
    return total


def column_dots(columns, vector):
    return [dot(column, vector) for column in columns]


def column_gram(columns, width):
    out = [[0.0] * width for _ in range(width)]
    for column in columns:
        for r in range(width):
            row = out[r]
            for c in range(width):
                row[c] += column[r] * column[c]
    return out


def add_to_diagonal(matrix, amount):
    for index, row in enumerate(matrix):
        row[index] += amount
    return matrix


def symmetric_eigen(a):
    n = len(a)
    a = [list(row) for row in a]
    v = [[1.0 if r == c else 0.0 for c in range(n)] for r in range(n)]
    for _ in range(JACOBI_SWEEPS):
        if off_diagonal_is_zero(a):
            break
        for p in range(n):
            for q in range(p + 1, n):
                rotate_away(a, v, p, q)
    return [a[index][index] for index in range(n)], v


def off_diagonal_is_zero(a):
    off = 0.0
    total = 0.0
    for r, row in enumerate(a):
        for c, value in enumerate(row):
            square = value * value
            total += square
            if r != c:
                off += square
    return off <= total * 1e-32


def rotate_away(a, v, p, q):
    if a[p][q] == 0.0:
        return
    theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
    t = math.copysign(1.0, theta) / (abs(theta) + math.sqrt(theta * theta + 1.0))
    c = 1.0 / math.sqrt(t * t + 1.0)
    s = t * c
    for row in a:
        akp, akq = row[p], row[q]
        row[p] = c * akp - s * akq
        row[q] = s * akp + c * akq
    row_p, row_q = a[p], a[q]
    for k in range(len(a)):
        apk, aqk = row_p[k], row_q[k]
        row_p[k] = c * apk - s * aqk
        row_q[k] = s * apk + c * aqk
    for row in v:
        vkp, vkq = row[p], row[q]
        row[p] = c * vkp - s * vkq
        row[q] = s * vkp + c * vkq


def pseudo_solve(matrix, rhs):
    n = len(rhs)
    eigenvalues, vectors = symmetric_eigen(matrix)
    largest = 0.0
    for value in eigenvalues:
        largest = max(largest, abs(value))
    floor = largest * RELATIVE_EIGEN_FLOOR
    out = [0.0] * n
    for k, eigenvalue in enumerate(eigenvalues):
        if abs(eigenvalue) <= floor or eigenvalue == 0.0:
            continue
        projection = 0.0
        for r in range(n):
            projection += vectors[r][k] * rhs[r]
        projection /= eigenvalue
        for r in range(n):
            out[r] += projection * vectors[r][k]
    return out
