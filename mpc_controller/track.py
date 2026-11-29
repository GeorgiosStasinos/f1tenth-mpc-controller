"""Periodic track geometry and coordinate interpolation."""

import math
from dataclasses import dataclass
from typing import Optional, Tuple
import numpy as np
from .math_utils import wrap_pi


@dataclass
class Track:
    s: np.ndarray
    kappa: np.ndarray
    x: Optional[np.ndarray] = None
    y: Optional[np.ndarray] = None
    theta: Optional[np.ndarray] = None
    w_left: Optional[np.ndarray] = None
    w_right: Optional[np.ndarray] = None

    @property
    def L(self) -> float:
        """True circumference of the closed track."""
        if len(self.s) == 0:
            return 1.0

        L = float(self.s[-1])

        if (
            self.x is not None
            and self.y is not None
            and len(self.x) == len(self.s)
            and len(self.y) == len(self.s)
            and len(self.s) >= 2
        ):
            dx_close = float(self.x[0] - self.x[-1])
            dy_close = float(self.y[0] - self.y[-1])
            L += math.hypot(dx_close, dy_close)

        return L

    def _interp_pair(self, arr: np.ndarray, s_query: float) -> float:
        """Periodic interpolation on a closed track."""
        L = self.L if self.L > 0 else 1.0
        s_wrapped = s_query % L
        idx = np.searchsorted(self.s, s_wrapped)

        if idx == 0:
            i0 = len(self.s) - 1
            i1 = 0
            s0 = float(self.s[i0]) - L
            s1 = float(self.s[i1])
        elif idx >= len(self.s):
            i0 = len(self.s) - 1
            i1 = 0
            s0 = float(self.s[i0])
            s1 = float(self.s[i1]) + L
        else:
            i0 = idx - 1
            i1 = idx
            s0 = float(self.s[i0])
            s1 = float(self.s[i1])

        a0 = float(arr[i0])
        a1 = float(arr[i1])

        if abs(s1 - s0) < 1e-9:
            return a0

        if self.theta is not None and arr is self.theta:
            d = wrap_pi(a1 - a0)
            w = (s_wrapped - s0) / (s1 - s0)
            return wrap_pi(a0 + w * d)

        w = (s_wrapped - s0) / (s1 - s0)
        return (1.0 - w) * a0 + w * a1

    def kappa_at(self, s_query: float) -> float:
        return float(self._interp_pair(self.kappa, s_query))

    def theta_at(self, s_query: float) -> Optional[float]:
        if self.theta is None:
            return None
        return float(self._interp_pair(self.theta, s_query))

    def widths_at(self, s_query: float, margin: float = 0.0) -> Tuple[Optional[float], Optional[float]]:
        if self.w_left is None or self.w_right is None:
            return None, None
        wl = float(self._interp_pair(self.w_left, s_query))
        wr = float(self._interp_pair(self.w_right, s_query))
        return max(0.0, wl - margin), max(0.0, wr - margin)
