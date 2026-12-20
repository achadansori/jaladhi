"""Where a point of the world lies in a picture of the film camera."""

import math

import numpy as np

W, H = 1920, 1080


def aim(eye, target):
    """Roll, pitch, yaw of a camera at 'eye' that looks at 'target' (arrays n x 3)."""
    d = np.asarray(target, float) - np.asarray(eye, float)
    return (
        np.zeros(len(d)),
        -np.arctan2(d[:, 2], np.hypot(d[:, 0], d[:, 1])),
        np.unwrap(np.arctan2(d[:, 1], d[:, 0])),
    )


def rotation(r, p, y):
    cr = math.cos(r)
    sr = math.sin(r)
    cp = math.cos(p)
    sp = math.sin(p)
    cy = math.cos(y)
    sy = math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def project(cam, fov, p):
    """Pixels (1920 x 1080) and distance of points p (n x 3) for one camera pose x y z roll pitch
    yaw.
    """
    c = (np.atleast_2d(p) - cam[:3]) @ rotation(*cam[3:])
    f = W / 2 / math.tan(fov / 2)
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.column_stack(
            [W / 2 - f * c[:, 1] / c[:, 0], H / 2 - f * c[:, 2] / c[:, 0], c[:, 0]]
        )
