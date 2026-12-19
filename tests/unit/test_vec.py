import math

import pytest

from furdf.core import vec
from furdf.core.vec import Frame, Line
from helpers.geom import frames_near, near

A = Frame.from_xyz_rpy((10.0, -20.0, 30.0), (0.4, -0.7, 2.1))
B = Frame.from_xyz_rpy((-5.0, 8.0, 1.5), (-1.1, 0.3, 0.9))


def test_basic_ops_return_tuples():
    assert vec.add((1, 2, 3), (4, 5, 6)) == (5, 7, 9) and vec.sub((1, 2, 3), (4, 5, 6)) == (-3, -3, -3)
    assert vec.mul((1, 2, 3), 2) == (2, 4, 6) and vec.dot((1, 2, 3), (4, 5, 6)) == 32
    assert vec.cross((1, 0, 0), (0, 1, 0)) == (0, 0, 1) and vec.length((3, 4, 12)) == 13.0
    assert vec.norm((0, 0, 5)) == (0.0, 0.0, 1.0) and vec.angle_deg((1, 0, 0), (1, 1, 0)) == pytest.approx(45.0)
    assert vec.angle_deg((0.1, 0.2, 0.3), (0.1, 0.2, 0.3)) == pytest.approx(0.0, abs=1e-5)     # 舍入不能让 acos 出 nan
    with pytest.raises(ValueError):
        vec.norm((0, 0, 0))


@pytest.mark.parametrize("rpy", [(0.1, 0.2, 0.3), (-2.5, 1.2, 3.0), (0.3, math.pi / 2, 0.5), (0.3, -math.pi / 2, 0.5), (0.0, 0.0, math.pi)])
def test_rpy_axes_roundtrip_including_gimbal_lock(rpy):
    x, y, z = vec.axes_from_rpy(rpy)
    back = vec.axes_from_rpy(vec.rpy_from_axes(x, y, z))
    assert near(back[0], x) and near(back[1], y) and near(back[2], z)


def test_rpy_is_urdf_convention_and_gimbal_lock_goes_to_roll():
    x, y, z = vec.axes_from_rpy((0.0, 0.0, math.pi / 2))          # 只有 yaw：x 轴转到父系的 +y
    assert near(x, (0, 1, 0)) and near(y, (-1, 0, 0)) and near(z, (0, 0, 1))
    x, y, z = vec.axes_from_rpy((math.pi / 2, 0.0, 0.0))          # 只有 roll：y 轴转到父系的 +z
    assert near(y, (0, 0, 1)) and near(z, (0, -1, 0))
    assert near(vec.rpy_from_axes(*vec.axes_from_rpy((0.1, 0.2, 0.3))), (0.1, 0.2, 0.3))
    assert near(vec.rpy_from_axes(*vec.axes_from_rpy((0.3, math.pi / 2, 0.5))), (0.3 - 0.5, math.pi / 2, 0.0))
    assert near(vec.rpy_from_axes(*vec.axes_from_rpy((0.3, -math.pi / 2, 0.5))), (0.3 + 0.5, -math.pi / 2, 0.0))


def test_frame_identities():
    I = Frame.identity()
    assert frames_near(A.compose(A.inverse()), I) and frames_near(A.inverse().compose(A), I)
    assert frames_near(A.compose(B.express_in(A)), B) and frames_near(A.compose(B).express_in(A), B)
    assert frames_near(A.inverse(), I.express_in(A))
    assert frames_near(Frame.from_mat4(A.to_mat4()), A)
    assert frames_near(Frame.from_mat4(vec.mat4_mul(A.to_mat4(), B.to_mat4())), A.compose(B))
    xyz, rpy = A.xyz_rpy()
    assert near(xyz, (10.0, -20.0, 30.0)) and near(rpy, (0.4, -0.7, 2.1))


def test_point_direction_rotated_translated():
    F = Frame.from_xyz_rpy((10.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2))
    assert near(F.point((1.0, 0.0, 0.0)), (10, 1, 0)) and near(F.direction((1.0, 0.0, 0.0)), (0, 1, 0))
    assert near(vec.mat4_apply(F.to_mat4(), (1.0, 0.0, 0.0)), (10, 1, 0)) and near(vec.mat4_rotate(F.to_mat4(), (1.0, 0.0, 0.0)), (0, 1, 0))
    R = F.rotated((0.0, 0.0, 1.0), math.pi / 2)                   # 轴过坐标系自己的原点：原点不动
    assert near(R.origin, (10, 0, 0)) and near(R.x, (-1, 0, 0)) and near(R.z, (0, 0, 1))
    T = F.translated((0.0, 0.0, 47.0))
    assert near(T.origin, (10, 0, 47)) and T.x == F.x


def test_mirrored_matrix_is_taken_as_is():
    m = (-1.0, 0.0, 0.0, 5.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    f = Frame.from_mat4(m)                                        # 不检查手性，不报错
    assert f.origin == (5.0, 0.0, 0.0) and f.x == (-1.0, 0.0, 0.0) and f.to_mat4() == m
    assert vec.mat4_det3(m) == -1.0 and vec.dot(vec.cross(f.x, f.y), f.z) == -1.0     # 左手系原样保留
    assert vec.mat4_apply(m, (1.0, 2.0, 3.0)) == (4.0, 2.0, 3.0)


def test_line_closest_point():
    assert Line((1.0, 2.0, 3.0), (0.0, 0.0, 1.0)).closest_point((7.0, -4.0, 9.5)) == (1.0, 2.0, 9.5)
    assert near(Line((0.0, 0.0, 0.0), vec.norm((1.0, 1.0, 0.0))).closest_point((2.0, 0.0, 5.0)), (1, 1, 0))
