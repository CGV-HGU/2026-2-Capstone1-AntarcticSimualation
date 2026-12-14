"""Pure transform helpers for chassis-mounted cameras."""

import math


def euler_xyz_quaternion(
    x_degrees: float, y_degrees: float, z_degrees: float
) -> tuple[float, float, float, float]:
    """Convert OpenUSD-style XYZ Euler angles to scalar-first quaternion."""
    x = math.radians(x_degrees) / 2.0
    y = math.radians(y_degrees) / 2.0
    z = math.radians(z_degrees) / 2.0
    cx, sx = math.cos(x), math.sin(x)
    cy, sy = math.cos(y), math.sin(y)
    cz, sz = math.cos(z), math.sin(z)
    return (
        cx * cy * cz - sx * sy * sz,
        sx * cy * cz + cx * sy * sz,
        cx * sy * cz - sx * cy * sz,
        cx * cy * sz + sx * sy * cz,
    )


def camera_look_at_quaternion(
    eye: tuple[float, float, float],
    target: tuple[float, float, float],
    up: tuple[float, float, float] = (0.0, 0.0, 1.0),
) -> tuple[float, float, float, float]:
    """Return an Isaac/USD scalar-first rotation for a camera looking at target.

    A USD camera's optical axis is local ``-Z`` and its image-up axis is local
    ``+Y``.  Building the complete orthonormal basis avoids guessing Euler
    angles, which is especially important for a rear/raised chase camera.
    """
    def normalize(vector: tuple[float, float, float]) -> tuple[float, float, float]:
        length = math.sqrt(sum(component * component for component in vector))
        if length <= 1e-12:
            raise ValueError("camera eye and target must be different")
        return tuple(component / length for component in vector)

    def cross(
        first: tuple[float, float, float], second: tuple[float, float, float]
    ) -> tuple[float, float, float]:
        return (
            first[1] * second[2] - first[2] * second[1],
            first[2] * second[0] - first[0] * second[2],
            first[0] * second[1] - first[1] * second[0],
        )

    forward = normalize(tuple(target[index] - eye[index] for index in range(3)))
    right = normalize(cross(forward, up))
    camera_up = cross(right, forward)
    # Matrix columns are transformed local camera +X, +Y, +Z.  Local -Z is
    # the optical axis, hence the final column is -forward.
    m00, m01, m02 = right[0], camera_up[0], -forward[0]
    m10, m11, m12 = right[1], camera_up[1], -forward[1]
    m20, m21, m22 = right[2], camera_up[2], -forward[2]
    trace = m00 + m11 + m22
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        return (
            0.25 * scale,
            (m21 - m12) / scale,
            (m02 - m20) / scale,
            (m10 - m01) / scale,
        )
    if m00 > m11 and m00 > m22:
        scale = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        return (
            (m21 - m12) / scale,
            0.25 * scale,
            (m01 + m10) / scale,
            (m02 + m20) / scale,
        )
    if m11 > m22:
        scale = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        return (
            (m02 - m20) / scale,
            (m01 + m10) / scale,
            0.25 * scale,
            (m12 + m21) / scale,
        )
    scale = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
    return (
        (m10 - m01) / scale,
        (m02 + m20) / scale,
        (m12 + m21) / scale,
        0.25 * scale,
    )
