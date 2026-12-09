"""Small, dependency-free attitude helpers used only for *display*."""
import math

GIMBAL_COS_PITCH = 1e-4   # ICD 0.3: ill-conditioned Euler projection threshold


def quaternion_matrix(q):
    """Rotation matrix of a Hamilton scalar-first body-to-world quaternion."""
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n == 0:
        raise ValueError("zero quaternion")
    w, x, y, z = w / n, x / n, y / n, z / n
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def rotate(matrix, vec):
    return tuple(sum(matrix[r][c] * vec[c] for c in range(3)) for r in range(3))


def euler_zyx(q):
    """(roll, pitch, yaw) in rad for R = Rz(yaw) Ry(pitch) Rx(roll), or None.

    None is returned when |cos(pitch)| <= 1e-4, where roll and yaw are not
    separately defined (the same rule the ICD uses for the legacy Yaw packet).
    """
    r = quaternion_matrix(q)
    pitch = math.asin(max(-1.0, min(1.0, -r[2][0])))
    if abs(math.cos(pitch)) <= GIMBAL_COS_PITCH:
        return None
    return math.atan2(r[2][1], r[2][2]), pitch, math.atan2(r[1][0], r[0][0])
