"""Optional integration test on a sourced ROS 2 environment with real OSQP."""
import numpy as np
import pytest


def test_node_qp_and_drive_callback(tmp_path):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('osqp')
    from mpc_controller.mpc_controller import IterativeRacingLineMPC
    angle = np.linspace(0, 2*np.pi, 120, endpoint=False)
    path = tmp_path / 'circle.csv'
    np.savetxt(path, np.column_stack([10*np.cos(angle), 10*np.sin(angle),
                                     np.full(120, 1.5), np.full(120, 1.5)]),
               delimiter=',', header='x_m,y_m,w_tr_left_m,w_tr_right_m', comments='')
    rclpy.init(args=['--ros-args', '-p', 'track_csv:=' + str(path),
                     '-p', 'log_dir:=' + str(tmp_path / 'runtime')])
    node = None
    try:
        node = IterativeRacingLineMPC()
        x0 = np.array([2., 0., 0.2, 0.01, 3., 0.1])
        xr, ur = node.build_reference_horizon(x0)
        xb, ub = node._rollout_nominal(x0, ur)
        A, B, C = node.atv_matrices(xb, ub)
        P, q, G, l, u = node.osqp_mats(A, B, C, x0, xr, ur)
        sol = node.solve_qp(P, q, G, l, u)
        assert sol is not None
        assert np.all(np.isfinite(sol))
        assert len(sol) == (node.N+1)*6 + node.N*2 + node.N
        np.testing.assert_allclose(sol[:6], x0, atol=0.01)
        node.have_pose = True
        node.x_meas = x0.copy()
        node.control_loop()
        assert len(node.curr_traj_u) == 1
    finally:
        if node is not None:
            node.learning_executor.shutdown(wait=True)
            node.destroy_node()
        rclpy.shutdown()
