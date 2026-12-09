"""Nó coordenador da tarefa de Pick-and-Place (máquina de estados + trajetória).

Recria conceitualmente a cena e as etapas do tutorial oficial do MoveIt (Kinetic):
    Mesa 1 (0.50, 0.00) -> pega cilindro -> levanta -> transporta ->
    Mesa 2 (0.00, 0.50) -> solta cilindro -> recua -> retorna à posição inicial.

Publica:
    /joint_states                  (sensor_msgs/JointState)
    /pick_place/phase              (std_msgs/String)
    /pick_place/object_attached    (std_msgs/Bool)
    /pick_place/target_pose        (geometry_msgs/PoseStamped)
    /pick_place/end_effector_pose  (geometry_msgs/PoseStamped)

Serviços:
    /pick_place/start              (std_srvs/Trigger)
    /pick_place/reset              (std_srvs/Trigger)
    /pick_place/toggle_loop        (std_srvs/Trigger)
"""
from dataclasses import dataclass
import math
from typing import List, Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from pick_place_demo.kinematics import (
    ALL_JOINT_NAMES,
    GRIPPER_CLOSED,
    GRIPPER_OPEN,
    HOME_JOINTS,
    forward_kinematics,
    rotation_matrix_to_quaternion,
    solve_ik,
    tcp_position,
)

# Posições da cena (equivalentes ao tutorial oficial do MoveIt Kinetic)
PICK_POS = [0.50, 0.00, 0.50]
PRE_PICK_POS = [0.38, 0.00, 0.50]
LIFT_PICK_POS = [0.50, 0.00, 0.68]

PLACE_POS = [0.00, 0.50, 0.50]
PRE_PLACE_POS = [0.00, 0.50, 0.68]
RETREAT_POS = [0.00, 0.38, 0.50]


@dataclass
class Segment:
    """Segmento de movimento da máquina de estados de pick-and-place."""
    phase: str
    mode: str                     # 'joint', 'cartesian', 'gripper', 'wait'
    duration: float
    q_target: Optional[List[float]] = None
    p_start: Optional[List[float]] = None
    p_end: Optional[List[float]] = None
    gripper_target: Optional[float] = None
    attach_at_end: Optional[bool] = None


def _smoothstep(u: float) -> float:
    """Perfil suave (ease-in / ease-out) para velocidade zero no início e no fim."""
    u = max(0.0, min(1.0, u))
    return 0.5 - 0.5 * math.cos(math.pi * u)


def _lerp_vec(a: List[float], b: List[float], s: float) -> List[float]:
    return [(1.0 - s) * a[i] + s * b[i] for i in range(len(a))]


class PickPlaceNode(Node):
    def __init__(self):
        super().__init__('pick_place_node')

        self.declare_parameter('auto_loop', True)
        self.declare_parameter('rate_hz', 30.0)

        self._auto_loop = bool(self.get_parameter('auto_loop').value)
        rate_hz = float(self.get_parameter('rate_hz').value)
        self._dt = 1.0 / rate_hz

        # Estado atual do manipulador e da tarefa
        self._q = list(HOME_JOINTS)
        self._gripper = GRIPPER_OPEN
        self._attached = False
        self._phase = 'HOME'
        self._running = True

        # Controle do segmento ativo
        self._segments: List[Segment] = self._build_cycle_segments()
        self._seg_idx = 0
        self._seg_elapsed = 0.0
        self._seg_q_start = list(self._q)
        self._seg_gripper_start = self._gripper

        # Publishers
        self._pub_joints = self.create_publisher(JointState, '/joint_states', 10)
        self._pub_phase = self.create_publisher(String, '/pick_place/phase', 10)
        self._pub_attached = self.create_publisher(Bool, '/pick_place/object_attached', 10)
        self._pub_target = self.create_publisher(PoseStamped, '/pick_place/target_pose', 10)
        self._pub_ee = self.create_publisher(PoseStamped, '/pick_place/end_effector_pose', 10)

        # Services
        self._srv_start = self.create_service(Trigger, '/pick_place/start', self._on_start)
        self._srv_reset = self.create_service(Trigger, '/pick_place/reset', self._on_reset)
        self._srv_loop = self.create_service(Trigger, '/pick_place/toggle_loop', self._on_toggle_loop)

        self._timer = self.create_timer(self._dt, self._step)
        self._enter_segment(0)
        self.get_logger().info(
            'Pick-and-Place iniciado (auto_loop=%s). Serviços: /pick_place/start, /pick_place/reset, /pick_place/toggle_loop'
            % self._auto_loop
        )

    def _build_cycle_segments(self) -> List[Segment]:
        """Planeja os pontos-chave do ciclo usando o solver de Cinemática Inversa."""
        seed_table1 = [0.0, -0.15, 1.85, -0.13, 0.0]
        res_pre_pick = solve_ik(PRE_PICK_POS, q_init=seed_table1)

        seed_table2 = [math.pi / 2.0, -0.15, 1.55, 0.17, 0.0]
        res_pre_place = solve_ik(PRE_PLACE_POS, q_init=seed_table2)

        return [
            Segment(phase='HOME', mode='wait', duration=1.2),
            Segment(phase='APPROACH_PICK', mode='joint', duration=2.2, q_target=res_pre_pick.joints),
            Segment(phase='MOVE_TO_PICK', mode='cartesian', duration=1.5, p_start=PRE_PICK_POS, p_end=PICK_POS),
            Segment(phase='CLOSE_GRIPPER', mode='gripper', duration=0.9, gripper_target=GRIPPER_CLOSED, attach_at_end=True),
            Segment(phase='LIFT_OBJECT', mode='cartesian', duration=1.5, p_start=PICK_POS, p_end=LIFT_PICK_POS),
            Segment(phase='TRANSPORT', mode='joint', duration=2.6, q_target=res_pre_place.joints),
            Segment(phase='LOWER_TO_PLACE', mode='cartesian', duration=1.5, p_start=PRE_PLACE_POS, p_end=PLACE_POS),
            Segment(phase='OPEN_GRIPPER', mode='gripper', duration=0.9, gripper_target=GRIPPER_OPEN, attach_at_end=False),
            Segment(phase='RETREAT', mode='cartesian', duration=1.4, p_start=PLACE_POS, p_end=RETREAT_POS),
            Segment(phase='RETURN_HOME', mode='joint', duration=2.2, q_target=list(HOME_JOINTS)),
            Segment(phase='DONE', mode='wait', duration=2.0),
        ]

    def _enter_segment(self, idx: int):
        self._seg_idx = idx
        self._seg_elapsed = 0.0
        self._seg_q_start = list(self._q)
        self._seg_gripper_start = self._gripper
        seg = self._segments[idx]
        self._phase = seg.phase
        self.get_logger().info(f'>> Fase: {seg.phase}')

        target_xyz = None
        if seg.p_end is not None:
            target_xyz = seg.p_end
        elif seg.q_target is not None:
            target_xyz = tcp_position(seg.q_target)
        if target_xyz is not None:
            self._publish_target_pose(target_xyz)

    def _publish_target_pose(self, xyz: List[float]):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.pose.position.x = float(xyz[0])
        msg.pose.position.y = float(xyz[1])
        msg.pose.position.z = float(xyz[2])
        msg.pose.orientation.w = 1.0
        self._pub_target.publish(msg)

    def _step(self):
        if self._running and self._seg_idx < len(self._segments):
            seg = self._segments[self._seg_idx]
            self._seg_elapsed += self._dt
            s = _smoothstep(self._seg_elapsed / max(seg.duration, 1e-3))

            if seg.mode == 'joint' and seg.q_target is not None:
                self._q = _lerp_vec(self._seg_q_start, seg.q_target, s)
            elif seg.mode == 'cartesian' and seg.p_start is not None and seg.p_end is not None:
                p_interp = _lerp_vec(seg.p_start, seg.p_end, s)
                res = solve_ik(p_interp, q_init=self._q)
                if res.converged:
                    self._q = res.joints
            elif seg.mode == 'gripper' and seg.gripper_target is not None:
                self._gripper = (1.0 - s) * self._seg_gripper_start + s * seg.gripper_target

            if self._seg_elapsed >= seg.duration:
                if seg.attach_at_end is not None:
                    self._attached = seg.attach_at_end

                next_idx = self._seg_idx + 1
                if next_idx < len(self._segments):
                    self._enter_segment(next_idx)
                else:
                    if self._auto_loop:
                        self._attached = False
                        self._gripper = GRIPPER_OPEN
                        self._enter_segment(0)
                    else:
                        self._running = False
                        self._phase = 'IDLE'
                        self.get_logger().info(
                            'Ciclo concluído. Chame /pick_place/start para executar novamente.'
                        )

        self._publish_state()

    def _publish_state(self):
        now = self.get_clock().now().to_msg()

        # 1. /joint_states (usado pelo robot_state_publisher, scene_node e monitor)
        js = JointState()
        js.header.stamp = now
        js.name = list(ALL_JOINT_NAMES)
        js.position = [float(v) for v in self._q] + [float(self._gripper), float(self._gripper)]
        self._pub_joints.publish(js)

        # 2. /pick_place/phase
        phase_msg = String()
        phase_msg.data = self._phase
        self._pub_phase.publish(phase_msg)

        # 3. /pick_place/object_attached
        att_msg = Bool()
        att_msg.data = self._attached
        self._pub_attached.publish(att_msg)

        # 4. /pick_place/end_effector_pose (cinemática direta do TCP)
        T_tcp = forward_kinematics(self._q)
        qx, qy, qz, qw = rotation_matrix_to_quaternion(T_tcp)
        ee = PoseStamped()
        ee.header.stamp = now
        ee.header.frame_id = 'base_link'
        ee.pose.position.x = float(T_tcp[0][3])
        ee.pose.position.y = float(T_tcp[1][3])
        ee.pose.position.z = float(T_tcp[2][3])
        ee.pose.orientation.x = qx
        ee.pose.orientation.y = qy
        ee.pose.orientation.z = qz
        ee.pose.orientation.w = qw
        self._pub_ee.publish(ee)

    def _on_start(self, request, response):
        self._q = list(HOME_JOINTS)
        self._gripper = GRIPPER_OPEN
        self._attached = False
        self._running = True
        self._enter_segment(0)
        response.success = True
        response.message = 'Novo ciclo de pick-and-place iniciado.'
        return response

    def _on_reset(self, request, response):
        self._q = list(HOME_JOINTS)
        self._gripper = GRIPPER_OPEN
        self._attached = False
        self._running = False
        self._phase = 'RESET'
        response.success = True
        response.message = 'Robô e cilindro resetados para a posição inicial (Mesa 1).'
        return response

    def _on_toggle_loop(self, request, response):
        self._auto_loop = not self._auto_loop
        response.success = True
        response.message = f'auto_loop agora está {"ATIVADO" if self._auto_loop else "DESATIVADO"}.'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
