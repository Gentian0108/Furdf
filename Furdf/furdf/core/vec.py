"""向量、4x4 矩阵和坐标系。纯标准库，全部返回元组；长度单位由调用方约定（核心层内部为 mm）。"""
import math
from dataclasses import dataclass

Vec = tuple[float, float, float]
Mat4 = tuple[float, ...]  # 16 个数，按行


def add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a: Vec, s: float) -> Vec:
    return (a[0] * s, a[1] * s, a[2] * s)


def dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def length(a: Vec) -> float:
    return math.sqrt(dot(a, a))


def norm(a: Vec) -> Vec:
    n = length(a)
    if n == 0.0:
        raise ValueError("零向量不能归一化")
    return (a[0] / n, a[1] / n, a[2] / n)


def angle_deg(a: Vec, b: Vec) -> float:
    c = dot(a, b) / (length(a) * length(b))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))  # 夹住，舍入不能让 acos 出 nan


def mat4_identity() -> Mat4:
    return (1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)


def mat4_mul(a: Mat4, b: Mat4) -> Mat4:
    return tuple(sum(a[r * 4 + k] * b[k * 4 + c] for k in range(4)) for r in range(4) for c in range(4))


def mat4_apply(m: Mat4, p: Vec) -> Vec:
    """点：旋转加平移。"""
    return tuple(m[r * 4] * p[0] + m[r * 4 + 1] * p[1] + m[r * 4 + 2] * p[2] + m[r * 4 + 3] for r in range(3))


def mat4_rotate(m: Mat4, v: Vec) -> Vec:
    """方向：只用 3x3 旋转部分。"""
    return tuple(m[r * 4] * v[0] + m[r * 4 + 1] * v[1] + m[r * 4 + 2] * v[2] for r in range(3))


def mat4_det3(m: Mat4) -> float:
    return (m[0] * (m[5] * m[10] - m[6] * m[9])
            - m[1] * (m[4] * m[10] - m[6] * m[8])
            + m[2] * (m[4] * m[9] - m[5] * m[8]))


def rpy_from_axes(x: Vec, y: Vec, z: Vec) -> Vec:
    """三轴在父系里的分量 -> URDF rpy（固定轴 XYZ，R = Rz(yaw) Ry(pitch) Rx(roll)）。

    万向节锁（pitch 接近 ±90 度）时 yaw 取 0，全部转角并入 roll。"""
    pitch = math.asin(max(-1.0, min(1.0, -x[2])))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(y[2], z[2])
        yaw = math.atan2(x[1], x[0])
    else:
        roll = math.atan2(-z[1], y[1])
        yaw = 0.0
    return (roll, pitch, yaw)


def axes_from_rpy(rpy: Vec) -> tuple[Vec, Vec, Vec]:
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return ((cy * cp, sy * cp, -sp),
            (cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr),
            (cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr))


@dataclass(frozen=True)
class Frame:
    origin: Vec
    x: Vec
    y: Vec
    z: Vec

    @staticmethod
    def identity() -> "Frame":
        return Frame((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

    @staticmethod
    def from_mat4(m: Mat4) -> "Frame":
        """按原样取，不正交化、不检查手性（镜像矩阵也收）。"""
        return Frame((m[3], m[7], m[11]), (m[0], m[4], m[8]), (m[1], m[5], m[9]), (m[2], m[6], m[10]))

    @staticmethod
    def from_xyz_rpy(xyz: Vec, rpy: Vec) -> "Frame":
        x, y, z = axes_from_rpy(rpy)
        return Frame(tuple(float(v) for v in xyz), x, y, z)

    def to_mat4(self) -> Mat4:
        x, y, z, o = self.x, self.y, self.z, self.origin
        return (x[0], y[0], z[0], o[0],
                x[1], y[1], z[1], o[1],
                x[2], y[2], z[2], o[2],
                0.0, 0.0, 0.0, 1.0)

    def xyz_rpy(self) -> tuple[Vec, Vec]:
        return self.origin, rpy_from_axes(self.x, self.y, self.z)

    def point(self, p: Vec) -> Vec:
        """self 里的点 -> 参考系。"""
        return add(self.origin, self.direction(p))

    def direction(self, v: Vec) -> Vec:
        return add(add(mul(self.x, v[0]), mul(self.y, v[1])), mul(self.z, v[2]))

    def compose(self, child: "Frame") -> "Frame":
        """child 表达在 self 里 -> 表达在 self 的参考系里。"""
        return Frame(self.point(child.origin), self.direction(child.x),
                     self.direction(child.y), self.direction(child.z))

    def _local(self, v: Vec) -> Vec:
        return (dot(self.x, v), dot(self.y, v), dot(self.z, v))

    def express_in(self, parent: "Frame") -> "Frame":
        """同一参考系里的两个坐标系 -> self 相对 parent（点乘 parent 的三轴，不换单位）。"""
        return Frame(parent._local(sub(self.origin, parent.origin)),
                     parent._local(self.x), parent._local(self.y), parent._local(self.z))

    def inverse(self) -> "Frame":
        return Frame.identity().express_in(self)

    def rotated(self, axis: Vec, angle: float) -> "Frame":
        """绕过原点、方向为 axis（参考系里）的轴转（罗德里格斯公式）。"""
        k = norm(axis)
        c, s = math.cos(angle), math.sin(angle)

        def rot(v: Vec) -> Vec:
            return add(add(mul(v, c), mul(cross(k, v), s)), mul(k, dot(k, v) * (1 - c)))

        return Frame(self.origin, rot(self.x), rot(self.y), rot(self.z))

    def translated(self, v: Vec) -> "Frame":
        return Frame(add(self.origin, v), self.x, self.y, self.z)


@dataclass(frozen=True)
class Line:
    point: Vec
    direction: Vec  # 单位向量

    def closest_point(self, p: Vec) -> Vec:
        return add(self.point, mul(self.direction, dot(sub(p, self.point), self.direction)))
