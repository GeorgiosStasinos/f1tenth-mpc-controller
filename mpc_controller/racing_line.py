"""Online trust-region iterative racing-line optimization."""

import csv
import math
import os
from typing import Tuple
import numpy as np
import osqp
from scipy import sparse
from .math_utils import circ_moving_average
from .track import Track
from .frenet import FrenetProjector


class RacingLineManager:
    """Lap-to-lap racing-line learner using Trust-Region Iterative Optimization (TR-ILC)."""

    def __init__(
        self, track: Track, frenet: FrenetProjector, ey_margin: float, log_dir: str, seed_laps: int,
        exploration_amp: float, accept_margin_sec: float, line_blend: float, smooth_window: int,
        vehicle_width: float, vehicle_length: float = 0.58,
        mincurv_enable: bool = True,
        wheelbase: float = 0.33, max_steer_rad: float = 0.35,
    ):
        self.track = track
        self.frenet = frenet
        self.ey_margin = ey_margin
        self.seed_laps = seed_laps
        self.vehicle_half_width = 0.5 * float(vehicle_width)
        self.vehicle_half_length = 0.5 * float(vehicle_length)
        
        # --- NEW: Trust Region Parameter ---
        # Re-purposing the old exploration_amp to define the width of the Trust Region tube.
        # A value of 0.35 means the algorithm can explore up to 0.35m away from the previous lap.
        self.exploration_tube = max(0.1, exploration_amp / 10.0) if exploration_amp > 1.0 else 0.35 
        
        self.accept_margin_sec = accept_margin_sec
        self.line_blend = line_blend
        self.smooth_window = smooth_window
        self.log_dir = log_dir

        self.mincurv_enable = mincurv_enable
        self.geometry_wheelbase = float(wheelbase)
        self.geometry_steer_limit = float(max_steer_rad)
        self._geom_cache = None
        self.best_line = np.zeros_like(track.s, dtype=float)
        self.candidate_line = self.best_line.copy()
        self.candidate_active = False

        self.best_lap_time = np.inf
        self.patience_counter = 0
        self.max_patience = 3

        # Optional, reversible geometry convergence switch.  It is NOT a
        # velocity-learning counter and leaves the 3-lap TR-ILC policy intact.
        # Only completed VALID non-record laps count towards convergence.
        self.line_auto_freeze_enabled = True
        self.line_frozen = False
        self.line_freeze_after_valid_laps = 3
        self.line_freeze_stagnant_valid_laps = 0
        self.line_freeze_candidate_tolerance_m = 0.02
        self.line_freeze_repeat_tolerance_m = 0.01
        self.line_freeze_required_repeats = 1  # 2 essentially identical QP proposals
        self.line_freeze_previous_proposal = None
        self.line_freeze_repeated_proposals = 0
        
        self.dynamic_kappa = track.kappa.copy()
        self.speed_kappa_smooth_window = 11
        self.speed_kappa = circ_moving_average(np.abs(track.kappa.copy()),self.speed_kappa_smooth_window)

        os.makedirs(self.log_dir, exist_ok=True)
        self._save_line_csv(os.path.join(self.log_dir, "best_line_init.csv"), self.best_line)

    def line_at(self, s_query: float) -> float:
        line = self.candidate_line if self.candidate_active else self.best_line
        return float(self.track._interp_pair(line, s_query))

    def active_line(self) -> np.ndarray:
        return self.candidate_line if self.candidate_active else self.best_line
        
    def dynamic_kappa_at(self, s_query: float) -> float:
        return float(self.track._interp_pair(self.dynamic_kappa, s_query))

    def speed_kappa_at(self, s_query: float) -> float:
        return float(self.track._interp_pair(self.speed_kappa, s_query))

    def _periodic_geometry_d1(self, values: np.ndarray) -> np.ndarray:
        values = np.asarray(
            values,
            dtype=float
        )

        s = self.track.s
        L = self.track.L
        n = len(values)

        out = np.zeros(
            n,
            dtype=float
        )

        if n < 3:
            return out

        for i in range(n):

            im = (i - 1) % n
            ip = (i + 1) % n

            si = float(s[i])
            sm = float(s[im])
            sp = float(s[ip])

            # Periodic s-coordinate around start/finish.
            if i == 0:
                sm -= L

            if i == n - 1:
                sp += L

            h_minus = si - sm
            h_plus = sp - si

            if (
                h_minus <= 1e-9
                or h_plus <= 1e-9
            ):
                continue

            fm = float(values[im])
            fi = float(values[i])
            fp = float(values[ip])

            out[i] = (-h_plus/ (h_minus* (h_minus + h_plus))* fm+ (h_plus - h_minus)/ (h_minus * h_plus)* fi+ h_minus/ (h_plus* (h_minus + h_plus))* fp)

        return out


    def _periodic_geometry_d2(self, values: np.ndarray) -> np.ndarray:
        values = np.asarray(values,dtype=float)

        s = self.track.s
        L = self.track.L
        n = len(values)

        out = np.zeros(n,dtype=float)

        if n < 3:
            return out

        for i in range(n):

            im = (i - 1) % n
            ip = (i + 1) % n

            si = float(s[i])
            sm = float(s[im])
            sp = float(s[ip])

            if i == 0:
                sm -= L

            if i == n - 1:
                sp += L

            h_minus = si - sm
            h_plus = sp - si

            if (h_minus <= 1e-9 or h_plus <= 1e-9):
                continue

            fm = float(values[im])
            fi = float(values[i])
            fp = float(values[ip])

            out[i] = 2.0 * (fm/ (h_minus* (h_minus + h_plus))- fi/ (h_minus * h_plus)+ fp/ (h_plus* (h_minus + h_plus)))

        return out

    def _update_dynamic_curvature(self):
        line = self.active_line()

        n = len(self.track.s)

        if n < 3:
            self.dynamic_kappa = (self.track.kappa.copy())
            return

        X = np.zeros(n,dtype=float)

        Y = np.zeros(n,dtype=float)

        for i, s_val in enumerate(self.track.s):

            X[i], Y[i] = (self.frenet.frenet_to_global(float(s_val),float(line[i])))

        Xp = self._periodic_geometry_d1(X)
        Yp = self._periodic_geometry_d1(Y)

        Xpp = self._periodic_geometry_d2(X)
        Ypp = self._periodic_geometry_d2(Y)

        tangent_sq = (Xp * Xp+ Yp * Yp)

        # Prevent numerical division by zero.
        tangent_sq = np.maximum(tangent_sq,1e-10)

        kappa_raw = (Xp * Ypp- Yp * Xpp) / np.power(tangent_sq,1.5)
        invalid = ~np.isfinite(kappa_raw)

        if np.any(invalid):

            previous = np.asarray(self.dynamic_kappa,dtype=float)

            kappa_raw[invalid] = (previous[invalid])
        raw_min = float(np.min(kappa_raw))
        raw_max = float(np.max(kappa_raw))
        raw_abs_max = float(np.max(np.abs(kappa_raw)))
        curvature_smooth_window = 3
        self.dynamic_kappa = circ_moving_average(kappa_raw, curvature_smooth_window)
        self.speed_kappa = circ_moving_average(np.abs(kappa_raw),self.speed_kappa_smooth_window)
        dk_regular = np.abs(np.diff(self.dynamic_kappa))
        dk_seam = abs(float(self.dynamic_kappa[0] - self.dynamic_kappa[-1]))
        median_dk = float(np.median(dk_regular)) if len(dk_regular) > 0 else 0.0

        # print(
        #     "[CURV] "
        #     f"raw=[{raw_min:.4f},{raw_max:.4f}] | "
        #     f"raw_abs={raw_abs_max:.4f} | "
        #     f"smooth=[{np.min(self.dynamic_kappa):.4f},{np.max(self.dynamic_kappa):.4f}] | "
        #     f"smooth_abs={np.max(np.abs(self.dynamic_kappa)):.4f} | "
        #     f"seam_dk={dk_seam:.6f} | "
        #     f"median_dk={median_dk:.6f}",
        #     flush=True
        # )

    def _periodic_diff_matrix(self, n: int, order: int) -> sparse.csc_matrix:
        rows, cols, data = [], [], []
        if order == 1:
            for i in range(n):
                rows += [i, i]
                cols += [i, (i + 1) % n]
                data += [-1.0, 1.0]
        elif order == 2:
            for i in range(n):
                rows += [i, i, i]
                cols += [(i - 1) % n, i, (i + 1) % n]
                data += [1.0, -2.0, 1.0]
        return sparse.csc_matrix((data, (rows, cols)), shape=(n, n))

    def _smooth_driven_telemetry(self, data_line: np.ndarray) -> np.ndarray:
        """Acts as a low-pass geometric filter for the car's actual driven path."""
        n = len(self.track.s)
        if n < 5 or not self.mincurv_enable:
            return self._clip_to_walls(circ_moving_average(data_line, self.smooth_window))

        D2 = self._periodic_diff_matrix(n, order=2)
        I = sparse.eye(n, format='csc')

        # Strong weight on the data, light weight on curvature to just smooth sensor noise
        P = (10.0 * (D2.T @ D2) + 50.0 * I).tocsc()
        
        clean_kappa = circ_moving_average(self.track.kappa, self.smooth_window)
        q = (10.0 * (D2.T @ clean_kappa)) - (50.0 * data_line)

        lo, hi = self._line_bounds()
        prob = osqp.OSQP()
        try:
            prob.setup(P=P, q=q, A=I, l=lo, u=hi, verbose=False, warm_start=True, eps_abs=1e-3, eps_rel=1e-3, max_iter=5000)
            res = prob.solve()
            if res.info.status_val in (1, 2):
                return circ_moving_average(np.asarray(res.x, dtype=float), self.smooth_window)
        except Exception:
            pass
        return self._clip_to_walls(circ_moving_average(data_line, self.smooth_window))

    def _executed_line_from_lap(self, X: np.ndarray) -> np.ndarray:
        line = self.active_line().copy()
        if X.shape[0] < 10:
            return line

        bins, cnts = np.zeros_like(self.track.s, dtype=float), np.zeros_like(self.track.s, dtype=float)
        ds_nom = float(np.median(np.diff(self.track.s))) if len(self.track.s) > 2 else 0.1
        max_accept_dist = max(0.15, 4.0 * ds_nom)

        for row in X:
            s_val = float(row[4] % self.track.L)
            idx = int(np.argmin(np.abs(self.track.s - s_val)))
            if abs(float(self.track.s[idx]) - s_val) <= max_accept_dist:
                bins[idx] += float(row[5])
                cnts[idx] += 1.0

        mask = cnts > 0.0
        if np.any(mask):
            line[mask] = bins[mask] / cnts[mask]

        return self._smooth_driven_telemetry(line)

    def finish_lap(self, lap_idx: int, stored_laps: int, lap_time: float, valid_lap: bool, X_lap: np.ndarray) -> Tuple[bool, float]:
        accepted = False

        # Observe *real* lap progress without changing the original candidate
        # acceptance algorithm.  Invalid laps interrupt the convergence streak.
        new_record = (valid_lap and
                      (not np.isfinite(self.best_lap_time) or
                       lap_time < self.best_lap_time - 1e-4))
        if new_record:
            self.line_freeze_stagnant_valid_laps = 0
            self.line_freeze_previous_proposal = None
            self.line_freeze_repeated_proposals = 0
        elif valid_lap:
            self.line_freeze_stagnant_valid_laps += 1
        else:
            self.line_freeze_stagnant_valid_laps = 0

        if self.line_frozen:
            # In velocity-only mode, best_line is IMMUTABLE.  A faster valid
            # complete lap can update its time, but may not blend telemetry
            # into a new geometry or activate a candidate.
            if new_record:
                self.best_lap_time = float(lap_time)
                accepted = True
            self.candidate_active = False
            self.candidate_line = self.best_line.copy()
            self._save_line_csv(
                os.path.join(self.log_dir, f"best_line_after_lap_{lap_idx:03d}.csv"),
                self.best_line)
            return accepted, float(self.best_lap_time)

        if valid_lap:
            executed_line = self._executed_line_from_lap(X_lap)
            blended_baseline = self.line_blend * executed_line + (1.0 - self.line_blend) * self.active_line()

            if not np.isfinite(self.best_lap_time) or (stored_laps <= self.seed_laps):
                self.best_line = blended_baseline
                self.best_lap_time = lap_time
                accepted = True
                self.candidate_active = False
                self.patience_counter = 0
            else:
                if lap_time <= (self.best_lap_time + self.accept_margin_sec):
                    self.best_line = blended_baseline
                    if lap_time < self.best_lap_time:
                        self.best_lap_time = lap_time
                    accepted = True
                    self.candidate_active = False
                    self.patience_counter = 0
                else:
                    self.patience_counter += 1
                    if self.patience_counter >= self.max_patience:
                        print(f"[TR-ILC] Candidate failed after {self.max_patience} laps; widening exploration tube to 1.20 m.")
                        self.candidate_active = False
                        self.patience_counter = 0
                        # Shrink the trust region by 25% to force the QP to find a different solution next lap
                        # self.exploration_tube *= 0.75 
                        self.exploration_tube = 1.2
                    else:
                        print(f"[TR-ILC] Waiting for velocity (Lap {self.patience_counter}/{self.max_patience}). Time: {lap_time:.3f}s (Best: {self.best_lap_time:.3f}s)")
                        # By NOT setting candidate_active = False, we lock the candidate in for the next lap.
        else:
            print("[TR-ILC] Invalid lap (crashed/off-track). Abandoning candidate.")
            self.candidate_active = False
            self.patience_counter = 0
            # self.exploration_tube *= 0.75

        # Only revert to baseline if the candidate was definitively accepted or abandoned
        if not self.candidate_active:
            self.candidate_line = self.best_line.copy()
            
        self._update_dynamic_curvature()
        self._save_line_csv(os.path.join(self.log_dir, f"best_line_after_lap_{lap_idx:03d}.csv"), self.best_line)
        return accepted, float(self.best_lap_time)

    def _candidate_geometry_cache(self):
        """Periodic XY geometry used ONLY by the racing-line candidate repair.

        The stencils and normals match the controller's Frenet-to-global map
        and its dynamic-curvature derivatives, including nonuniform sampling.
        """
        if getattr(self, '_geom_cache', None) is not None:
            return self._geom_cache

        tr = self.track
        if tr.x is None or tr.y is None or tr.theta is None:
            return None
        n = len(tr.s)
        if n < 5:
            return None
        s = np.asarray(tr.s, dtype=float)
        if not np.all(np.isfinite(s)) or np.any(np.diff(s) <= 0.0):
            return None

        rows, cols, d1_data, d2_data = [], [], [], []
        L = float(tr.L)
        for i in range(n):
            im = (i - 1) % n
            ip = (i + 1) % n
            sm = float(s[im]) - (L if i == 0 else 0.0)
            sp = float(s[ip]) + (L if i == n - 1 else 0.0)
            hm = float(s[i]) - sm
            hp = sp - float(s[i])
            if hm <= 1e-7 or hp <= 1e-7:
                return None
            rows.extend((i, i, i))
            cols.extend((im, i, ip))
            d1_data.extend((
                -hp / (hm * (hm + hp)),
                (hp - hm) / (hm * hp),
                hm / (hp * (hm + hp)),
            ))
            d2_data.extend((
                2.0 / (hm * (hm + hp)),
                -2.0 / (hm * hp),
                2.0 / (hp * (hm + hp)),
            ))

        D1 = sparse.csc_matrix((d1_data, (rows, cols)), shape=(n, n))
        D2 = sparse.csc_matrix((d2_data, (rows, cols)), shape=(n, n))
        nx = -np.sin(tr.theta)
        ny = np.cos(tr.theta)
        X1 = (D1 @ sparse.diags(nx)).tocsc()
        Y1 = (D1 @ sparse.diags(ny)).tocsc()
        X2 = (D2 @ sparse.diags(nx)).tocsc()
        Y2 = (D2 @ sparse.diags(ny)).tocsc()

        # Exact forward-progress map in the original Frenet coordinates.
        center = np.column_stack((tr.x, tr.y)).astype(float)
        normals = np.column_stack((nx, ny))
        segment = np.roll(center, -1, axis=0) - center
        seg_len = np.linalg.norm(segment, axis=1)
        if np.any(seg_len <= 1e-7):
            return None
        tangent = segment / seg_len[:, None]
        a0 = -np.sum(tangent * normals, axis=1)
        a1 = np.sum(tangent * np.roll(normals, -1, axis=0), axis=1)
        ids = np.arange(n)
        A_progress = sparse.csc_matrix((
            np.r_[a0, a1],
            (np.r_[ids, ids], np.r_[ids, (ids + 1) % n]),
        ), shape=(n, n))

        self._geom_cache = (D1, D2, X1, Y1, X2, Y2, nx, ny,
                            A_progress, seg_len)
        return self._geom_cache

    def _actual_candidate_curvature(self, ey, with_jacobian=False):
        """Real XY curvature and its analytic derivative with respect to ey."""
        cached = self._candidate_geometry_cache()
        if cached is None:
            return None
        D1, D2, X1, Y1, X2, Y2, nx, ny, _, _ = cached
        px = self.track.x + nx * ey
        py = self.track.y + ny * ey
        xp = D1 @ px
        yp = D1 @ py
        xpp = D2 @ px
        ypp = D2 @ py
        v2 = np.maximum(xp * xp + yp * yp, 1e-10)
        cross = xp * ypp - yp * xpp
        kappa = cross / (v2 ** 1.5)
        if not np.all(np.isfinite(kappa)):
            return None
        if not with_jacobian:
            return kappa

        dcross = (sparse.diags(ypp) @ X1
                  + sparse.diags(xp) @ Y2
                  - sparse.diags(xpp) @ Y1
                  - sparse.diags(yp) @ X2)
        dv2 = 2.0 * (sparse.diags(xp) @ X1
                     + sparse.diags(yp) @ Y1)
        J = (sparse.diags(v2 ** -1.5) @ dcross
             - sparse.diags(1.5 * cross * v2 ** -2.5) @ dv2).tocsc()
        return kappa, J

    def _repair_candidate_geometry(self, raw, lo, hi):
        """Safeguarded actual-XY-curvature SQP repair of the ORIGINAL QP line.

        Never expands the original trust region or changes the original
        minimum-curvature QP proposal. This code is only invoked when the
        original proposal is geometrically defective.
        """
        cache = self._candidate_geometry_cache()
        if cache is None:
            return raw
        D1, _, _, _, _, _, _, _, A_progress, seg_len = cache
        k0 = self._actual_candidate_curvature(raw)
        if k0 is None:
            return self.best_line.copy()
        dk0 = D1 @ k0
        p0 = (seg_len + A_progress @ raw) / seg_len

        # Kinematic bicycle curvature bound from the actual controller limits.
        kmax = math.tan(self.geometry_steer_limit) / self.geometry_wheelbase
        dkmax = 1.0  # curvature-change threshold per centreline metre
        pmin = 0.43  # preserve at least 43% of centreline forward progress

        ds_nom = max(1e-4, float(np.median(np.diff(self.track.s))))
        D2_qp = self._periodic_diff_matrix(len(raw), 2) / (ds_nom ** 2)
        center_kappa = self._actual_candidate_curvature(np.zeros_like(raw))
        if center_kappa is None:
            return self.best_line.copy()
        approx = center_kappa + D2_qp @ raw
        mismatch = float(np.max(np.abs(k0 - approx)))
        defect = (float(np.max(np.abs(k0))) > kmax
                  or float(np.max(np.abs(dk0))) > dkmax
                  or float(np.min(p0)) < pmin - 1e-4
                  or mismatch > 0.30)
        if not defect:
            return raw

        # Anchor strongly to the original QP line to preserve apex placement.
        anchor_weight = 5.0
        curv_weight = 1.0
        # curvature_slope_weight = 0.15 # Only for Austin and Silverstone
        curvature_slope_weight = 0.05
        k_limit_weight = 70.0
        dk_limit_weight = 12.0

        eye = sparse.eye(len(raw), format='csc')
        A = sparse.vstack((eye, A_progress), format='csc')
        ref = np.asarray(raw, dtype=float).copy()
        current = ref.copy()

        def merit(e):
            kv = self._actual_candidate_curvature(e)
            if kv is None:
                return float('inf')
            dkv = D1 @ kv
            k_violate = np.maximum(np.abs(kv) - kmax, 0.0)
            dk_violate = np.maximum(np.abs(dkv) - dkmax, 0.0)
            return float(
                0.5 * anchor_weight * np.dot(e - ref, e - ref)
                + 0.5 * curv_weight * np.dot(kv, kv)
                + 0.5 * curvature_slope_weight * np.dot(dkv, dkv)
                + 0.5 * k_limit_weight * np.dot(k_violate, k_violate)
                + 0.5 * dk_limit_weight * np.dot(dk_violate, dk_violate)
            )

        for _ in range(3):
            result = self._actual_candidate_curvature(current, with_jacobian=True)
            if result is None:
                break
            k, J = result
            dk = D1 @ k
            DJ = (D1 @ J).tocsc()
            active_k = (np.abs(k) > kmax).astype(float)
            active_dk = (np.abs(dk) > dkmax).astype(float)

            H = (anchor_weight * eye
                 + curv_weight * (J.T @ J)
                 + curvature_slope_weight * (DJ.T @ DJ)
                 + k_limit_weight * (J.T @ sparse.diags(active_k) @ J)
                 + dk_limit_weight * (DJ.T @ sparse.diags(active_dk) @ DJ)).tocsc()
            grad = (anchor_weight * (current - ref)
                    + curv_weight * (J.T @ k)
                    + curvature_slope_weight * (DJ.T @ dk)
                    + k_limit_weight * (J.T @ (np.sign(k) * np.maximum(np.abs(k) - kmax, 0.0)))
                    + dk_limit_weight * (DJ.T @ (np.sign(dk) * np.maximum(np.abs(dk) - dkmax, 0.0))))

            lower = np.r_[lo - current,
                          (pmin - 1.0) * seg_len - A_progress @ current]
            upper = np.r_[hi - current, np.full(len(raw), np.inf)]
            try:
                problem = osqp.OSQP()
                problem.setup(P=H, q=np.asarray(grad).ravel(), A=A,
                              l=lower, u=upper, verbose=False,
                              warm_start=True, eps_abs=1e-5, eps_rel=1e-5,
                              max_iter=20000)
                solution = problem.solve()
                if solution.info.status_val not in (1, 2):
                    break
                step = np.asarray(solution.x, dtype=float)
                if not np.all(np.isfinite(step)):
                    break
            except Exception as exc:
                print(f'[GEOM-QP] geometry repair solver failed: {exc}')
                break

            old_cost = merit(current)
            improved = False
            for alpha in (1.0, 0.8, 0.6, 0.4, 0.2, 0.1):
                trial = current + alpha * step
                if (np.any(trial < lo - 5e-4)
                        or np.any(trial > hi + 5e-4)):
                    continue
                if merit(trial) < old_cost - 1e-8:
                    current = trial
                    improved = True
                    break
            if not improved:
                break

        k1 = self._actual_candidate_curvature(current)
        if k1 is None:
            return self.best_line.copy()
        dk1 = D1 @ k1
        p1 = (seg_len + A_progress @ current) / seg_len
        k0_max = float(np.max(np.abs(k0)))
        k1_max = float(np.max(np.abs(k1)))
        dk0_max = float(np.max(np.abs(dk0)))
        dk1_max = float(np.max(np.abs(dk1)))
        p1_min = float(np.min(p1))
        print('[GEOM-QP] actual curvature %.3f -> %.3f 1/m | '
              'curvature slope %.3f -> %.3f 1/m^2 | '
              'progress %.3f -> %.3f | max |de| %.3f m'
              % (k0_max, k1_max, dk0_max, dk1_max,
                 float(np.min(p0)), p1_min,
                 float(np.max(np.abs(current - ref)))))

        # Never publish a newly generated line with unresolved geometric
        # defects worse than the original. Refuse the unsafe candidate.
        if (not np.all(np.isfinite(current))
                or np.any(current < lo - 5e-4)
                or np.any(current > hi + 5e-4)
                or p1_min < pmin - 0.002
                or k1_max > max(kmax + 0.03, k0_max + 0.01)
                or dk1_max > max(dkmax + 0.10, dk0_max + 0.05)):
            print('[GEOM-QP] Rejected non-feasible geometry; keeping last best line.')
            return self.best_line.copy()

        return current

    def maybe_freeze_on_plateau(self) -> bool:
        """Freeze only at a completed candidate boundary after geometry convergence.

        A five-valid-lap time plateau alone is insufficient.  We also require
        two essentially identical generated proposals OR a candidate already
        almost identical to the best line.  Never freeze mid-candidate.
        """
        if (not self.line_auto_freeze_enabled or self.line_frozen or
                self.candidate_active or
                self.line_freeze_stagnant_valid_laps < self.line_freeze_after_valid_laps or
                not np.isfinite(self.best_lap_time) or
                self.line_freeze_previous_proposal is None):
            return False
        repeated = (self.line_freeze_repeated_proposals >=
                    self.line_freeze_required_repeats)
        nearly_best = (np.max(np.abs(self.line_freeze_previous_proposal -
                                     self.best_line)) <=
                       self.line_freeze_candidate_tolerance_m)
        if not (repeated or nearly_best):
            return False
        self.line_frozen = True
        self.candidate_active = False
        self.candidate_line = self.best_line.copy()
        self.patience_counter = 0
        self._update_dynamic_curvature()
        print('[LINE-FROZEN] best accepted racing line locked; '
              f'no_record_valid_laps={self.line_freeze_stagnant_valid_laps} '
              f'repeated_proposals={self.line_freeze_repeated_proposals} '
              f'near_best={nearly_best}; VELOCITY-ONLY mode', flush=True)
        return True

    def unfreeze_line(self):
        """Explicit escape hatch: resume normal TR-ILC at the next boundary."""
        self.line_frozen = False
        self.line_freeze_stagnant_valid_laps = 0
        self.line_freeze_previous_proposal = None
        self.line_freeze_repeated_proposals = 0
        self.candidate_active = False
        self.candidate_line = self.best_line.copy()
        self._update_dynamic_curvature()
        print('[LINE-UNFROZEN] geometry search reenabled', flush=True)

    def prepare_next_candidate(self, stored_laps: int):
        """Generates the next optimal racing line using Trust-Region Iterative Optimization."""
        if self.line_frozen:
            # The MPC uses the last accepted best line.  Do NOT generate any
            # more geometry until unfreeze_line() is explicitly called.
            return
        if stored_laps < max(2, self.seed_laps):
            self.candidate_active = True
            self.candidate_line = self.best_line.copy()
            self._update_dynamic_curvature()
            return

        if self.candidate_active:
            return

        n = len(self.track.s)
        ds = float(np.median(np.diff(self.track.s)))
        if ds < 1e-3: ds = 0.1

        D2 = self._periodic_diff_matrix(n, order=2) / (ds ** 2)
        P = (D2.T @ D2).tocsc()
        q = D2.T @ self.track.kappa
        I = sparse.eye(n, format='csc')

        lo, hi = np.zeros(n), np.zeros(n)
        for i, s in enumerate(self.track.s):
            legal_lo, legal_hi = self._legal_center_bounds_at(float(s))

            trust_lo = self.best_line[i] - self.exploration_tube
            trust_hi = self.best_line[i] + self.exploration_tube

            lo[i] = max(legal_lo, trust_lo)
            hi[i] = min(legal_hi, trust_hi)

        prob = osqp.OSQP()
        try:
            prob.setup(P=P, q=q, A=I, l=lo, u=hi, verbose=False, warm_start=True, eps_abs=1e-4, eps_rel=1e-4, max_iter=20000)
            res = prob.solve()
            if res.info.status_val in (1, 2):
                cand = np.asarray(res.x, dtype=float)
            else:
                cand = self.best_line.copy()
        except Exception:
            cand = self.best_line.copy()
        
        # Preserve the exact original QP proposal; repair only if needed.
        cand = self._repair_candidate_geometry(cand, lo, hi)

        # Convergence telemetry only; does not modify the actual QP output.
        previous = self.line_freeze_previous_proposal
        if previous is not None and previous.shape == cand.shape and \
                np.max(np.abs(previous - cand)) <= self.line_freeze_repeat_tolerance_m:
            self.line_freeze_repeated_proposals += 1
        else:
            self.line_freeze_repeated_proposals = 0
        self.line_freeze_previous_proposal = cand.copy()

        self.candidate_line = cand
        self.candidate_active = True
        self._update_dynamic_curvature() 
        
        self._save_line_csv(os.path.join(self.log_dir, f"candidate_line_lap_{stored_laps:03d}.csv"), cand)
        print(f"Generated TR-ILC candidate line for lap {stored_laps} with {self.exploration_tube:.2f}m Trust Region.")

    # --- Boundaries & I/O Utilities ---
    def _legal_center_bounds_at(self, s_query: float) -> Tuple[float, float]:
        wl, wr = self.track.widths_at(float(s_query), margin=0.0)

        if wl is None or wr is None:
            lim = self.ey_abs_fallback()
            return -lim, lim

        allowed_overhang = max(0.0,self.vehicle_half_width - self.ey_margin)

        ey_lo = -wr - allowed_overhang
        ey_hi = wl + allowed_overhang

        return ey_lo, ey_hi

    def _line_bounds(self) -> Tuple[np.ndarray, np.ndarray]:
        n = len(self.track.s)
        lo = -self.ey_abs_fallback() * np.ones(n, dtype=float)
        hi = self.ey_abs_fallback() * np.ones(n, dtype=float)

        if self.track.w_left is None or self.track.w_right is None:
            return lo, hi

        for i, s in enumerate(self.track.s):
            lo[i], hi[i] = self._legal_center_bounds_at(float(s))
        return lo, hi

    def ey_abs_fallback(self) -> float:
        return 1.5

    def _clip_to_walls(self, line: np.ndarray) -> np.ndarray:
        lo, hi = self._line_bounds()
        return np.minimum(np.maximum(line.copy(), lo), hi)

    def _save_line_csv(self, path: str, line: np.ndarray):
        with open(path, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['s', 'ey_ref'])
            for s, ey in zip(self.track.s, line):
                wr.writerow([float(s), float(ey)])
