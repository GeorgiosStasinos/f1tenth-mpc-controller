"""ROS path and marker publication."""

import numpy as np
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker


class VisualizationMixin:
    """ROS path and marker publication."""

    def publish_learned_line(self):
        if not self.have_pose:
            return
            
        try:
            time_now = self.get_clock().now().to_msg()

            path_best = Path()
            path_best.header.frame_id = self.viz_frame
            path_best.header.stamp = time_now
            
            for i, s_val in enumerate(self.track.s):
                xg, yg = self.frenet.frenet_to_global(float(s_val), float(self.line_mgr.best_line[i]))
                ps = PoseStamped()
                ps.header = path_best.header
                ps.pose.position.x = float(xg)
                ps.pose.position.y = float(yg)
                ps.pose.orientation.w = 1.0
                path_best.poses.append(ps)
                
            self.pub_best_line.publish(path_best)

            path_cand = Path()
            path_cand.header.frame_id = self.viz_frame
            path_cand.header.stamp = time_now
            
            for i, s_val in enumerate(self.track.s):
                xg, yg = self.frenet.frenet_to_global(float(s_val), float(self.line_mgr.candidate_line[i]))
                ps = PoseStamped()
                ps.header = path_cand.header
                ps.pose.position.x = float(xg)
                ps.pose.position.y = float(yg)
                ps.pose.orientation.w = 1.0
                path_cand.poses.append(ps)
                
            self.pub_cand_line.publish(path_cand)

        except Exception as e:
            self.get_logger().warn(f"Full line viz failed: {e}")


    def publish_preview(self, Xseq: np.ndarray):
        try:
            pts_xy = []
            for k in range(Xseq.shape[0]):
                s_k = float(Xseq[k, 4])
                ey_k = float(Xseq[k, 5])
                xg, yg = self.frenet.frenet_to_global(s_k, ey_k)
                pts_xy.append((xg, yg))

            path = Path()
            path.header.frame_id = self.viz_frame
            path.header.stamp = self.get_clock().now().to_msg()
            for xg, yg in pts_xy:
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position.x = float(xg)
                ps.pose.position.y = float(yg)
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            self.pub_path.publish(path)

            m = Marker()
            m.header = path.header
            m.ns = self.viz_ns
            m.id = 0
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = 0.03
            m.color.a = 1.0
            m.color.r = 0.1
            m.color.g = 0.9
            m.color.b = 0.1
            m.points = [Point(x=float(xg), y=float(yg), z=0.02) for xg, yg in pts_xy]
            self.pub_mark.publish(m)

        except Exception as e:
            self.get_logger().warn(f"viz failed: {e}")
