"""Nó dedicado de Cinemática Inversa (IK) para a arquitetura ROS 2.

- Assina:   /pick_place/target_pose  (geometry_msgs/PoseStamped)
- Publica:  /pick_place/ik_solution  (sensor_msgs/JointState)
            /pick_place/ik_metrics   (std_msgs/String)
- Serviço:  /ik_solver/test_pose     (std_srvs/Trigger)
            Permite disparar um cálculo de IK ao vivo no terminal durante a apresentação.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from pick_place_demo.kinematics import ARM_JOINT_NAMES, HOME_JOINTS, solve_ik


class IKSolverNode(Node):
    def __init__(self):
        super().__init__('ik_solver_node')
        self._last_q = list(HOME_JOINTS)

        self._sub_target = self.create_subscription(
            PoseStamped, '/pick_place/target_pose', self._on_target_pose, 10
        )
        self._pub_solution = self.create_publisher(JointState, '/pick_place/ik_solution', 10)
        self._pub_metrics = self.create_publisher(String, '/pick_place/ik_metrics', 10)
        self._srv_test = self.create_service(Trigger, '/ik_solver/test_pose', self._on_test_pose)

        self.get_logger().info(
            'IK Solver iniciado. Escutando /pick_place/target_pose | Serviço: /ik_solver/test_pose'
        )

    def _solve_and_publish(self, target_xyz, log_result: bool = False):
        res = solve_ik(
            target_pos=target_xyz,
            target_pitch=math.pi / 2.0,
            target_roll=0.0,
            q_init=self._last_q,
        )
        if res.converged:
            self._last_q = list(res.joints)

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(ARM_JOINT_NAMES)
        js.position = [float(v) for v in res.joints]
        self._pub_solution.publish(js)

        metrics_text = (
            f'alvo=({target_xyz[0]:.3f}, {target_xyz[1]:.3f}, {target_xyz[2]:.3f}) m | '
            f'convergiu={res.converged} | erro={res.position_error * 1000.0:.3f} mm | '
            f'iters={res.iterations} | manipulabilidade={res.manipulability:.4f}'
        )
        msg = String()
        msg.data = metrics_text
        self._pub_metrics.publish(msg)

        if log_result:
            self.get_logger().info(f'[IK] {metrics_text}')

        return res, metrics_text

    def _on_target_pose(self, msg: PoseStamped):
        p = msg.pose.position
        self._solve_and_publish([p.x, p.y, p.z], log_result=False)

    def _on_test_pose(self, request, response):
        """Resolve IK sob demanda para o ponto de pega na Mesa 1 (0.50, 0.00, 0.50)."""
        target = [0.50, 0.00, 0.50]
        res, summary = self._solve_and_publish(target, log_result=True)
        angles_deg = ', '.join(
            f'{name}={math.degrees(val):.1f}deg'
            for name, val in zip(ARM_JOINT_NAMES, res.joints)
        )
        response.success = bool(res.converged)
        response.message = f'{summary} | {angles_deg}'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = IKSolverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
