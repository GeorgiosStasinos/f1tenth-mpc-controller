"""OSQP solve and numerical warm start."""

import osqp


class SolverMixin:
    """OSQP solve and numerical warm start."""

    def solve_qp(self, P, q, A, l, u):
        prob = osqp.OSQP()
        prob.setup(
            P=P, q=q, A=A, l=l, u=u, verbose=False, warm_start=True,
            eps_abs=1e-3, eps_rel=1e-3, max_iter=20000, polish=True
        )

        try:
            if self.prev_osqp_x is not None:
                prob.warm_start(x=self.prev_osqp_x, y=self.prev_osqp_y)
        except Exception:
            pass

        res = prob.solve()
        if res.info.status_val not in (1, 2):
            self.qp_fail_in_lap += 1
            self.get_logger().warn(f"OSQP status: {res.info.status}. Using fallback control.")
            return None

        self.prev_osqp_x = res.x
        try:
            self.prev_osqp_y = res.y
        except Exception:
            self.prev_osqp_y = None
        return res.x
