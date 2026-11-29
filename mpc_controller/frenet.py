"""Segment projection and Frenet-to-global conversion."""

import math
from typing import Tuple
from .math_utils import sat
from .math_utils import wrap_pi
from .track import Track


class FrenetProjector:
    def __init__(self, track: Track):
        self.track = track
        self.has_xy = (track.x is not None) and (track.y is not None) and (track.theta is not None)
        self.last_idx = 0

    def project(self, x: float, y: float, yaw: float):
        if not self.has_xy:
            return x, y, yaw

        n = len(self.track.s)
        if n < 2:
            return 0.0, 0.0, 0.0

        best = None
        for off in range(-25, 26):                 
            i0        = (self.last_idx + off) % n
            i1        = (i0 + 1) % n
            cand      = self._segment_project(x, y, i0, i1)
            if best is None or cand[0] < best[0]:
                best = cand

        if best is None or best[0] > 1.5**2:
            for i0 in range(n):
                i1   = (i0 + 1) % n
                cand = self._segment_project(x, y, i0, i1)
                if cand[0] < best[0]:
                    best = cand

        _, s_cl, e_y, seg_idx = best
        self.last_idx = seg_idx

        th     = float(self.track._interp_pair(self.track.theta, s_cl))
        e_psi  = wrap_pi(yaw - th)
        return float(s_cl), float(e_y), float(e_psi)

    def _segment_project(self, px: float, py: float, i0: int, i1: int):
            """Vector-projects the car's global position onto the track segment to find lateral error and arc length."""
            tx0, ty0 = float(self.track.x[i0]), float(self.track.y[i0])
            tx1, ty1 = float(self.track.x[i1]), float(self.track.y[i1])

            vx, vy          = tx1 - tx0, ty1 - ty0
            seg_len2        = vx*vx + vy*vy
            if seg_len2 < 1e-9:                        
                return 1e9, 0.0, 0.0, i0

            t               = sat(((px-tx0)*vx + (py-ty0)*vy)/seg_len2, 0.0, 1.0)
            xproj, yproj    = tx0 + t*vx, ty0 + t*vy
            dx,    dy       = px  - xproj, py  - yproj
            dist2           = dx*dx + dy*dy

            s0, s1          = float(self.track.s[i0]), float(self.track.s[i1])
            if i1 == 0 and i0 == len(self.track.s)-1:   
                s1 += self.track.L
            sproj           = (s0 + t*(s1-s0)) % self.track.L

            th              = float(self.track._interp_pair(self.track.theta, sproj))
            nx,   ny        = -math.sin(th),  math.cos(th)
            ey              = (px-xproj)*nx + (py-yproj)*ny

            return dist2, sproj, ey, i0

    def frenet_to_global(self, s: float, ey: float) -> Tuple[float, float]:
        if not self.has_xy:
            return s, ey

        xc = self.track._interp_pair(self.track.x, s)
        yc = self.track._interp_pair(self.track.y, s)
        th = self.track._interp_pair(self.track.theta, s)

        nx, ny = -math.sin(th), math.cos(th)
        return float(xc + nx * ey), float(yc + ny * ey)
