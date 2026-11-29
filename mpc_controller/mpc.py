"""Kinematic prediction, reference horizon and sparse QP formulation."""

import math
import numpy as np
from scipy import sparse
from .math_utils import sat
from .math_utils import wrap_pi


class MPCMixin:
    """Kinematic prediction, reference horizon and sparse QP formulation."""

    def _rollout_nominal(self, x0: np.ndarray, uref: np.ndarray):
        """Reachable nominal state/input trajectory used for LTV linearization."""
        xbar = np.zeros((self.N + 1, 6), dtype=float)
        ubar = np.zeros((self.N, 2), dtype=float)

        xbar[0] = x0.copy()

        delta_prev = float(self.u_prev[0])
        a_prev = float(self.u_prev[1])

        for k in range(self.N):
            vx, vy, wz, epsi, s, ey = xbar[k]

            delta_target = float(uref[k, 0])
            a_target = float(uref[k, 1])

            if self.delta_rate_max > 0.0:
                ddelta = self.delta_rate_max * self.dt
                delta_lo = max(self.delta_min, delta_prev - ddelta)
                delta_hi = min(self.delta_max, delta_prev + ddelta)
                delta = sat(delta_target, delta_lo, delta_hi)
            else:
                delta = sat(delta_target, self.delta_min, self.delta_max)

            if self.a_rate_max > 0.0:
                da = self.a_rate_max * self.dt
                a_lo = max(self.a_min, a_prev - da)
                a_hi = min(self.a_max, a_prev + da)
                a = sat(a_target, a_lo, a_hi)
            else:
                a = sat(a_target, self.a_min, self.a_max)

            ubar[k, 0] = delta
            ubar[k, 1] = a

            kappa = self.track.kappa_at(s)
            den = max(1e-3, 1.0 - kappa * ey)

            cos_e = math.cos(epsi)
            sin_e = math.sin(epsi)

            s_dot = (vx * cos_e - vy * sin_e) / den
            ey_dot = vx * sin_e + vy * cos_e
            wz_next = vx * math.tan(delta) / self.L_wb
            epsi_dot = wz_next - kappa * s_dot

            xbar[k + 1, 0] = sat(vx + self.dt * a, 0.0, self.vx_max)
            xbar[k + 1, 1] = 0.0
            xbar[k + 1, 2] = wz_next
            xbar[k + 1, 3] = wrap_pi(epsi + self.dt * epsi_dot)
            xbar[k + 1, 4] = s + self.dt * s_dot
            xbar[k + 1, 5] = ey + self.dt * ey_dot

            delta_prev = delta
            a_prev = a

        return xbar, ubar


    def atv_matrices(self, xbar_seq: np.ndarray, ubar_seq: np.ndarray):
        """Calculates the exact analytical Jacobian matrices for real-time non-linear model linearization."""
        A_list, B_list, C_list = [], [], []

        for k in range(self.N):
            xref = xbar_seq[k]
            uref = ubar_seq[k]

            vx, vy, wz, epsi, s, ey = xref
            delta_ref = uref[0]

            kappa = self.track.kappa_at(s)
            den = max(1e-3, 1.0 - kappa * ey)

            cos_e = math.cos(epsi)
            sin_e = math.sin(epsi)

            tan_del = math.tan(delta_ref)
            cos_del = math.cos(delta_ref)
            sec2_del = 1.0 / max(1e-4, cos_del * cos_del)

            wz_alg = vx * tan_del / self.L_wb
            s_dot = (vx * cos_e - vy * sin_e) / den
            f_epsi = wz_alg - s_dot * kappa
            f_s = s_dot
            f_ey = vx * sin_e + vy * cos_e

            dfepsi = np.zeros(6)
            dfepsi[0] = (tan_del / self.L_wb) - (cos_e / den) * kappa
            dfepsi[1] = (sin_e / den) * kappa
            dfepsi[2] = 0.0
            dfepsi[3] = ((vx * sin_e + vy * cos_e) / den) * kappa
            dfepsi[5] = -((vx * cos_e - vy * sin_e) * kappa * kappa) / (den * den)

            dfs = np.zeros(6)
            dfs[0] = cos_e / den
            dfs[1] = -sin_e / den
            dfs[3] = (-vx * sin_e - vy * cos_e) / den
            dfs[5] = (vx * cos_e - vy * sin_e) * kappa / (den * den)

            dfey = np.zeros(6)
            dfey[0] = sin_e
            dfey[1] = cos_e
            dfey[3] = vx * cos_e - vy * sin_e

            A = np.zeros((6, 6))
            B = np.zeros((6, 2))
            C = np.zeros(6)

            A[0, 0] = 1.0
            B[0, 1] = self.dt

            A[1, :] = 0.0
            B[1, :] = 0.0
            C[1] = 0.0

            A[2, 0] = tan_del / self.L_wb
            B[2, 0] = vx * sec2_del / self.L_wb
            C[2] = wz_alg - A[2, 0] * vx - B[2, 0] * delta_ref

            A[3, :] = np.eye(6)[3, :] + self.dt * dfepsi
            B[3, 0] = self.dt * vx * sec2_del / self.L_wb
            C[3] = self.dt * (f_epsi - dfepsi @ xref) - B[3, 0] * delta_ref

            A[4, :] = np.eye(6)[4, :] + self.dt * dfs
            C[4] = self.dt * (f_s - dfs @ xref)

            A[5, :] = np.eye(6)[5, :] + self.dt * dfey
            C[5] = self.dt * (f_ey - dfey @ xref)

            A_list.append(A)
            B_list.append(B)
            C_list.append(C)

        return A_list, B_list, C_list


    def build_reference_horizon(self, x0: np.ndarray):
        """Desired racing-line and velocity reference."""
        xref = np.zeros((self.N + 1, 6), dtype=float)
        uref = np.zeros((self.N, 2), dtype=float)

        s0 = float(x0[4])
        s_ref = [s0]
        vx_ref = [float(self.vel_mgr.speed_at(s0))]

        for k in range(1, self.N + 1):
            s_curr = float(s_ref[-1])
            vx_curr = max(float(vx_ref[-1]), self.vx_min)
            ey_curr = self.line_mgr.line_at(s_curr)
            kappa_c = self.track.kappa_at(s_curr)
            denom = max(0.1, 1.0 - kappa_c * ey_curr)

            ds_diff = 0.2
            ey_fw = self.line_mgr.line_at(s_curr + ds_diff)
            ey_bw = self.line_mgr.line_at(s_curr - ds_diff)
            deyds = (ey_fw - ey_bw) / (2.0 * ds_diff)
            epsi_curr = math.atan2(deyds, denom)

            s_dot = (vx_curr * math.cos(epsi_curr)) / denom
            s_next = s_curr + s_dot * self.dt

            s_ref.append(s_next)
            vx_ref.append(float(self.vel_mgr.speed_at(s_next)))

        for k in range(self.N + 1):
            s_k = float(s_ref[k])
            ey_k = self.line_mgr.line_at(s_k)

            ds_diff = 0.2
            ey_fw = self.line_mgr.line_at(s_k + ds_diff)
            ey_bw = self.line_mgr.line_at(s_k - ds_diff)
            deyds = (ey_fw - ey_bw) / (2.0 * ds_diff)

            kappa_c = self.track.kappa_at(s_k)
            denom = max(0.1, 1.0 - kappa_c * ey_k)
            epsi_ref = math.atan2(deyds, denom)

            kappa_line = self.line_mgr.dynamic_kappa_at(s_k)
            delta_ref = sat(
                self.steer_sign * self.ff_gain * math.atan(self.L_wb * kappa_line),
                self.delta_min,
                self.delta_max
            )

            xref[k, 0] = vx_ref[k]
            xref[k, 1] = 0.0
            xref[k, 2] = vx_ref[k] * math.tan(delta_ref) / self.L_wb
            xref[k, 3] = epsi_ref
            xref[k, 4] = s_k
            xref[k, 5] = ey_k

        for k in range(self.N):
            kappa_k = self.line_mgr.dynamic_kappa_at(s_ref[k])

            delta_ff = self.steer_sign * self.ff_gain * math.atan(self.L_wb * kappa_k)
            a_ff = (vx_ref[k + 1] - vx_ref[k]) / self.dt

            uref[k, 0] = sat(delta_ff, self.delta_min, self.delta_max)
            uref[k, 1] = sat(a_ff, self.a_min, self.a_max)

        return xref, uref


    def osqp_mats(self, A_list, B_list, C_list, x0, xref, uref):
        """Assembles the sparse QP matrices, applying steering-rate penalties and slack variables for stability."""
        n_x, n_u, N = 6, 2, self.N
        n_s = N  
        Xn = (N + 1) * n_x
        Un = N * n_u
        Sn = n_s
        Zn = Xn + Un + Sn

        def idx_slack(k_from_1: int) -> int:
            return Xn + Un + (k_from_1 - 1)

        P = sparse.lil_matrix((Zn, Zn))
        q = np.zeros(Zn)

        for k in range(N):
            idx = slice(k * n_x, (k + 1) * n_x)
            P[idx, idx] += 2.0 * self.dt * self.Q
            q[idx] += -2.0 * self.dt * (self.Q @ xref[k])

        idxN = slice(N * n_x, (N + 1) * n_x)
        P[idxN, idxN] += 2.0 * self.Qf
        q[idxN] += -2.0 * (self.Qf @ xref[N])

        for k in range(N):
            idxu = slice(Xn + k * n_u, Xn + (k + 1) * n_u)
            P[idxu, idxu] += 2.0 * self.dt * self.R
            q[idxu] += -2.0 * self.dt * (self.R @ uref[k])

        for k in range(1, N + 1):
            islk = idx_slack(k)
            P[islk, islk] += 2.0 * self.dt * self.w_slack

        # if self.rho_du > 0.0:
        #     D = np.zeros((N * n_u, Un))
        #     d = np.zeros(N * n_u)

        #     D[0:n_u, 0:n_u] = np.eye(n_u)
        #     d[0:n_u] = self.u_prev.copy()

        #     for k in range(1, N):
        #         r0 = k * n_u
        #         c0 = k * n_u
        #         cp = (k - 1) * n_u
        #         D[r0:r0 + n_u, c0:c0 + n_u] = np.eye(n_u)
        #         D[r0:r0 + n_u, cp:cp + n_u] = -np.eye(n_u)

        #     Hdu = D.T @ D
        #     bdu = D.T @ d

        #     P[Xn:Xn + Un, Xn:Xn + Un] += 2.0 * self.rho_du * Hdu
        #     q[Xn:Xn + Un] += -2.0 * self.rho_du * bdu

        if self.tune_rho_delta > 0.0 or self.tune_rho_a > 0.0:

            D = np.zeros((N * n_u, Un))
            d = np.zeros(N * n_u)

            D[0:n_u, 0:n_u] = np.eye(n_u)
            d[0:n_u] = self.u_prev.copy()

            for k in range(1, N):
                r0 = k * n_u
                c0 = k * n_u
                cp = (k - 1) * n_u

                D[r0:r0 + n_u, c0:c0 + n_u] = np.eye(n_u)
                D[r0:r0 + n_u, cp:cp + n_u] = -np.eye(n_u)

            weights = np.tile(np.array([self.tune_rho_delta,self.tune_rho_a]),N)

            Wdu = np.diag(weights)

            Hdu = D.T @ Wdu @ D
            bdu = D.T @ Wdu @ d

            P[Xn:Xn + Un, Xn:Xn + Un] += 2.0 * Hdu
            q[Xn:Xn + Un] += -2.0 * bdu

        rows, cols, data = [], [], []
        l = []
        u = []

        def add_row(entries, low, high):
            r = len(l)
            for c, v in entries:
                rows.append(r)
                cols.append(c)
                data.append(v)
            l.append(low)
            u.append(high)

        for i in range(n_x):
            add_row([(i, 1.0)], x0[i], x0[i])

        for k in range(N):
            A = A_list[k]
            B = B_list[k]
            C = C_list[k]

            for i in range(n_x):
                row = [((k + 1) * n_x + i, 1.0)]
                for jx in range(n_x):
                    val = -A[i, jx]
                    if val != 0.0:
                        row.append((k * n_x + jx, val))
                for ju in range(n_u):
                    val = -B[i, ju]
                    if val != 0.0:
                        row.append((Xn + k * n_u + ju, val))
                add_row(row, C[i], C[i])

        # Startup: the first predicted velocity cannot jump from rest to
        # vx_min under the acceleration and acceleration-slew limits.
        # Relax ONLY the lower bound until vx_min becomes reachable.
        reachable_vx = max(0.0, float(x0[0]))
        reachable_a = float(self.u_prev[1])
        for k in range(1, N + 1):
            if self.a_rate_max > 0.0:
                reachable_a = min(self.a_max,
                                  reachable_a + self.a_rate_max * self.dt)
            else:
                reachable_a = self.a_max
            reachable_vx = max(0.0, reachable_vx + self.dt * reachable_a)
            stage_vx_min = min(self.vx_min, reachable_vx)
            add_row([(k * n_x + 0, 1.0)], stage_vx_min, self.vx_max)
            add_row([(k * n_x + 1, 1.0)], -self.vy_abs_max, self.vy_abs_max)
            add_row([(k * n_x + 2, 1.0)], -self.wz_abs_max, self.wz_abs_max)
            add_row([(k * n_x + 3, 1.0)], -self.epsi_abs_max, self.epsi_abs_max)

            #here 
            s_ref_k = float(xref[k, 4])

            if self.track.w_left is not None and self.track.w_right is not None:
                wl, wr = self.track.widths_at(s_ref_k, margin=0.0)

                half_width = 0.5 * self.vehicle_width

                # hard_lo = -wr - half_width
                # hard_hi = wl + half_width

                hard_margin = 0.00

                hard_lo = -wr - max(0.0, half_width - hard_margin)
                hard_hi = wl + max(0.0, half_width - hard_margin)

                preferred_overhang = max(0.0,half_width - self.ey_margin)

                soft_lo = -wr - preferred_overhang
                soft_hi = wl + preferred_overhang

            else:
                hard_lo = -self.ey_abs_max
                hard_hi = self.ey_abs_max
                soft_lo = hard_lo
                soft_hi = hard_hi

            # HARD track-limit constraint.
            # add_row([(k * n_x + 5, 1.0)],hard_lo,hard_hi)

            # SOFT preferred boundary.
            islk = idx_slack(k)

            add_row([(k * n_x + 5, 1.0), (islk, -1.0)],-np.inf,soft_hi)
            add_row([(k * n_x + 5, 1.0), (islk, 1.0)],soft_lo,np.inf)
            add_row([(islk, 1.0)],0.0,np.inf)            

        for k in range(N):
            add_row([(Xn + k * n_u + 0, 1.0)], self.delta_min, self.delta_max)
            add_row([(Xn + k * n_u + 1, 1.0)], self.a_min, self.a_max)

        dmax = self.delta_rate_max * self.dt if self.delta_rate_max > 0 else None
        amax = self.a_rate_max * self.dt if self.a_rate_max > 0 else None

        if dmax is not None:
            add_row([(Xn + 0, 1.0)], self.u_prev[0] - dmax, self.u_prev[0] + dmax)
            for k in range(1, N):
                add_row([(Xn + k * n_u + 0, 1.0), (Xn + (k - 1) * n_u + 0, -1.0)], -dmax, dmax)

        if amax is not None:
            add_row([(Xn + 1, 1.0)], self.u_prev[1] - amax, self.u_prev[1] + amax)
            for k in range(1, N):
                add_row([(Xn + k * n_u + 1, 1.0), (Xn + (k - 1) * n_u + 1, -1.0)], -amax, amax)

        Aqp = sparse.csc_matrix((data, (rows, cols)), shape=(len(l), Zn))
        return sparse.csc_matrix(P), q, Aqp, np.array(l), np.array(u)
