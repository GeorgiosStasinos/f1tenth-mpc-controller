"""Shared numerical helpers for closed-track control."""

import math
import numpy as np


def sat(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def circ_moving_average(x: np.ndarray, w: int) -> np.ndarray:
    if w <= 1:
        return x.copy()
    pad = w // 2
    xp = np.pad(x, (pad, pad), mode='wrap')
    ker = np.ones(w, dtype=float) / float(w)
    y = np.convolve(xp, ker, mode='same')
    return y[pad:-pad]
