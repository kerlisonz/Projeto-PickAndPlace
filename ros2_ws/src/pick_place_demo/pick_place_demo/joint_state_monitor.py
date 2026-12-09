"""Nó de monitoramento: exibe ao vivo sensores (/joint_states), fase e pose do TCP.

Útil durante a demonstração no seminário para correlacionar o movimento no RViz2
com os ângulos de junta (saída da Cinemática Inversa) e a posição do efetuador.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class JointStateMonitor(Node):
    def __init__(self):
        super().__init__('joint_state_monitor')
        self._last_print = 0.0
        self._phase = '---'
        self._tcp = None

        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        self.create_subscription(String, '/pick_place/phase', self._on_phase, 10)
        self.create_subscription(PoseStamped, '/pick_place/end_effector_pose', self._on_ee_pose, 10)
        self.get_logger().info('Monitor iniciado, aguardando /joint_states ...')

    def _on_phase(self, msg: String):
        self._phase = msg.data

    def _on_ee_pose(self, msg: PoseStamped):
        p = msg.pose.position
        self._tcp = (p.x, p.y, p.z)

    def _on_joint_state(self, msg: JointState):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self._last_print < 1.0:
            return
        self._last_print = now

        arm_parts = []
        gripper_val = None
        for name, pos in zip(msg.name, msg.position):
            if name.startswith('joint'):
                arm_parts.append(f'{name}={math.degrees(pos):+5.1f}deg')
            elif name == 'gripper_left_joint':
                gripper_val = pos

        tcp_str = (
            f'TCP=({self._tcp[0]:.2f}, {self._tcp[1]:.2f}, {self._tcp[2]:.2f})m'
            if self._tcp is not None
            else 'TCP=---'
        )
        grip_str = f'garra={gripper_val * 1000:.0f}mm' if gripper_val is not None else ''
        self.get_logger().info(
            f'[{self._phase:<14}] {tcp_str} | {grip_str} | {", ".join(arm_parts)}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = JointStateMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
