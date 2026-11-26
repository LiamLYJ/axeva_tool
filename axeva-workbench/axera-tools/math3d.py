"""Small, dependency-free linear algebra. Quaternions are scalar-first, active rotations."""
import math


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def norm(v):
    return math.sqrt(dot(v, v))


def unit(v):
    n = norm(v)
    if n < 1e-12 or not math.isfinite(n):
        raise ValueError('向量长度无效')
    return [x/n for x in v]


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def angle(a, b):
    return math.acos(max(-1., min(1., dot(unit(a), unit(b)))))


def mul(a, b):
    w, x, y, z = a
    v, i, j, k = b
    return [w*v-x*i-y*j-z*k, w*i+x*v+y*k-z*j,
            w*j-x*k+y*v+z*i, w*k+x*j-y*i+z*v]


def conj(q):
    return [q[0], -q[1], -q[2], -q[3]]


def rotate(q, v):
    return mul(mul(q, [0., *v]), conj(q))[1:]


def axis_angle(axis, radians):
    return [math.cos(radians/2), *[x*math.sin(radians/2) for x in unit(axis)]]


def rpy(roll, pitch, yaw=0.):
    return mul(mul(axis_angle([0, 0, 1], yaw), axis_angle([0, 1, 0], pitch)),
               axis_angle([1, 0, 0], roll))


def solve(a, b):
    """Gaussian elimination with pivoting; reject unobservable fits."""
    n = len(b)
    rows = [list(row)+[value] for row, value in zip(a, b)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda i: abs(rows[i][col]))
        if abs(rows[pivot][col]) < 1e-9:
            raise ValueError('样本方向不足，无法求解；请增加不同方向的姿态')
        rows[col], rows[pivot] = rows[pivot], rows[col]
        scale = rows[col][col]
        rows[col] = [x/scale for x in rows[col]]
        for i in range(n):
            if i != col:
                factor = rows[i][col]
                rows[i] = [x-factor*y for x, y in zip(rows[i], rows[col])]
    return [row[-1] for row in rows]


def least_squares(rows, values):
    n = len(rows[0])
    return solve([[sum(r[i]*r[j] for r in rows) for j in range(n)] for i in range(n)],
                 [sum(r[i]*y for r, y in zip(rows, values)) for i in range(n)])


def largest_eigenvector(matrix):
    """Jacobi symmetric eigensolver, avoiding power iteration's sign/degeneracy traps."""
    a = [list(row) for row in matrix]
    n = len(a)
    v = [[float(i == j) for j in range(n)] for i in range(n)]
    for _ in range(100):
        p, q = max(((i, j) for i in range(n) for j in range(i+1, n)),
                   key=lambda ij: abs(a[ij[0]][ij[1]]))
        if abs(a[p][q]) < 1e-13:
            break
        theta = .5*math.atan2(2*a[p][q], a[q][q]-a[p][p])
        c, s = math.cos(theta), math.sin(theta)
        for k in range(n):
            if k not in (p, q):
                kp, kq = a[k][p], a[k][q]
                a[k][p] = a[p][k] = c*kp-s*kq
                a[k][q] = a[q][k] = s*kp+c*kq
        pp, qq, pq = a[p][p], a[q][q], a[p][q]
        a[p][p] = c*c*pp-2*s*c*pq+s*s*qq
        a[q][q] = s*s*pp+2*s*c*pq+c*c*qq
        a[p][q] = a[q][p] = 0.
        for k in range(n):
            vp, vq = v[k][p], v[k][q]
            v[k][p], v[k][q] = c*vp-s*vq, s*vp+c*vq
    index = max(range(n), key=lambda i: a[i][i])
    result = unit([v[k][index] for k in range(n)])
    return result if result[0] >= 0 else [-x for x in result]


def fit_rotation(pairs):
    """Wahba fit: find q for rotate(q, measured) == reference, equal pose weights."""
    if len(pairs) < 3:
        raise ValueError('安装方向至少需要三个姿态')
    for which in (0, 1):
        vectors = [unit(pair[which]) for pair in pairs]
        if max(norm(cross(a, b)) for a in vectors for b in vectors) < .25:
            raise ValueError('姿态方向过于接近；需要明显不同的俯仰和横滚姿态')
        distinct = {tuple(round(x, 3) for x in vector) for vector in vectors}
        if len(distinct) < 3:
            raise ValueError('至少需要三个不同的参考方向，重复采同一姿态不能增加可观测性')
    # Minimize ||q*(0,m) - (0,e)*q||², homogeneous in the unit quaternion.
    normal = [[0.]*4 for _ in range(4)]
    for measured, expected in pairs:
        m, e = unit(measured), unit(expected)
        d = [e[i]-m[i] for i in range(3)]
        t = [m[i]+e[i] for i in range(3)]
        rows = [[0., *d], [-d[0], 0., t[2], -t[1]],
                [-d[1], -t[2], 0., t[0]], [-d[2], t[1], -t[0], 0.]]
        for i in range(4):
            for j in range(4):
                normal[i][j] -= sum(row[i]*row[j] for row in rows)
    q = largest_eigenvector(normal)
    errors = [math.degrees(angle(rotate(q, m), e)) for m, e in pairs]
    return q, errors
