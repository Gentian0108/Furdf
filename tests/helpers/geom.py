def near(a, b, tol=1e-9):
    return len(a) == len(b) and all(abs(p - q) <= tol for p, q in zip(a, b))


def frames_near(f, g, tol=1e-9):
    return near(f.origin, g.origin, tol) and near(f.x, g.x, tol) and near(f.y, g.y, tol) and near(f.z, g.z, tol)
