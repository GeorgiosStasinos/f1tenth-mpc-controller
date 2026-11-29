"""CSV loading and periodic geometry derivatives."""

import math
import numpy as np
import pandas as pd
from .math_utils import wrap_pi
from .track import Track


class TrackLoaderMixin:
    """CSV loading and periodic geometry derivatives."""

    def _load_track(self, path: str) -> Track:
        df = pd.read_csv(path)

        def canon(name: str) -> str:
            return name.strip().lstrip('#').strip().lower()

        cols = {canon(c): c for c in df.columns}

        def get_any(names):
            for n in names:
                if n in cols:
                    return df[cols[n]].to_numpy(dtype=float)
            return None

        s = get_any(['s', 's_m', 'arc_length', 'arclength'])
        x = get_any(['x', 'x_m'])
        y = get_any(['y', 'y_m'])
        theta = get_any(['theta', 'theta_rad', 'heading'])
        kappa = get_any(['kappa', 'curvature', 'k'])
        w_left = get_any(['w_tr_left', 'w_tr_left_m', 'w_left', 'width_left'])
        w_right = get_any(['w_tr_right', 'w_tr_right_m', 'w_right', 'width_right'])

        if s is None and x is not None and y is not None:
            dx = np.diff(x, prepend=x[0])
            dy = np.diff(y, prepend=y[0])
            s = np.cumsum(np.hypot(dx, dy))
            s -= s[0]

        if s is None:
            raise ValueError("Track must contain either s or x/y coordinates.")

        # ---------------------------------------------------------
        # Sort geometry BEFORE calculating derivatives
        # ---------------------------------------------------------
        order = np.argsort(s)

        s = s[order]
        s = s - s[0]

        x = x[order] if x is not None else None
        y = y[order] if y is not None else None

        if theta is not None:
            theta = theta[order]

        if kappa is not None:
            kappa = kappa[order]

        if w_left is not None:
            w_left = w_left[order]

        if w_right is not None:
            w_right = w_right[order]

        # ---------------------------------------------------------
        # True closed-track circumference
        # ---------------------------------------------------------
        if x is not None and y is not None and len(s) >= 2:
            ds_close = math.hypot(
                float(x[0] - x[-1]),
                float(y[0] - y[-1]),
            )
            L_closed = float(s[-1]) + ds_close
        else:
            L_closed = float(s[-1])

        # ---------------------------------------------------------
        # Periodic first derivative on a non-uniform closed grid
        # ---------------------------------------------------------
        def periodic_d1(values: np.ndarray, angle: bool = False) -> np.ndarray:
            values = np.asarray(values, dtype=float)
            n = len(values)
            out = np.zeros(n, dtype=float)

            if n < 3:
                return out

            for i in range(n):
                im = (i - 1) % n
                ip = (i + 1) % n

                si = float(s[i])
                sm = float(s[im])
                sp = float(s[ip])

                # Unwrap the s-coordinate around the start/finish seam
                if i == 0:
                    sm -= L_closed

                if i == n - 1:
                    sp += L_closed

                h_minus = si - sm
                h_plus = sp - si

                if h_minus <= 1e-9 or h_plus <= 1e-9:
                    continue

                vi = float(values[i])
                vm = float(values[im])
                vp = float(values[ip])

                # Angles must be locally unwrapped before differentiation
                if angle:
                    vm = vi + wrap_pi(vm - vi)
                    vp = vi + wrap_pi(vp - vi)

                # Three-point first derivative for unequal spacing
                out[i] = (
                    -h_plus / (h_minus * (h_minus + h_plus)) * vm
                    + (h_plus - h_minus) / (h_minus * h_plus) * vi
                    + h_minus / (h_plus * (h_minus + h_plus)) * vp
                )

            return out

        if theta is None and x is not None and y is not None:
            dx_ds = periodic_d1(x)
            dy_ds = periodic_d1(y)

            theta = np.unwrap(np.arctan2(dy_ds, dx_ds))

        if kappa is None and theta is not None:
            kappa = periodic_d1(theta, angle=True)

        return Track(
            s=s.astype(float), kappa=kappa.astype(float), x=x.astype(float) if x is not None else None,
            y=y.astype(float) if y is not None else None, theta=theta.astype(float) if theta is not None else None,
            w_left=w_left.astype(float) if w_left is not None else None, w_right=w_right.astype(float) if w_right is not None else None
        )
