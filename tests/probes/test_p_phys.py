import math
from fprobe_lib import p_phys

I4 = (1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)

def test_point_mass_about_origin():
    m, c, i = p_phys.combine([(2.0, (1.0, 2.0, 0.0), (8.0, 2.0, 10.0, -4.0, 0.0, 0.0), I4)])
    assert (m, c) == (2.0, (1.0, 2.0, 0.0)) and all(abs(a - b) < 1e-12 for a, b in zip(i, (8.0, 2.0, 10.0, -4.0, 0.0, 0.0)))

def test_translated_and_rotated_instance():
    t = (0, -1, 0, 100, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)            # 绕 z 转 90°，再平移 (100, 0, 0)
    m, c, i = p_phys.combine([(1.0, (0.0, 0.0, 0.0), (1.0, 2.0, 3.0, 0.0, 0.0, 0.0), t)])
    assert c == (100.0, 0.0, 0.0)
    assert all(abs(a - b) < 1e-9 for a, b in zip(i, (2.0, 1.0 + 1e4, 3.0 + 1e4, 0.0, 0.0, 0.0)))
