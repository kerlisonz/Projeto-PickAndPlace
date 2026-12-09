"""Nó de cena 3D para o RViz2 (mesas, cilindro, texto da fase e trilha do TCP).

Reproduz visualmente a cena clássica do tutorial MoveIt (Kinetic):
    - Mesa 1 (Pick):  centro (0.50, 0.00, 0.20), dimensões (0.24, 0.40, 0.40)
    - Mesa 2 (Place): centro (0.00, 0.50, 0.20), dimensões (0.40, 0.24, 0.40)
    - Objeto: cilindro azul de raio 0.02 m e altura 0.20 m
      * Antes da pega: sobre a Mesa 1 em (0.50, 0.00, 0.50)
      * Agarrado: acompanha ao vivo a posição do TCP (via Cinemática Direta)
      * Após soltura: repousa sobre a Mesa 2 em (0.00, 0.50, 0.50)
"""
from collections import deque

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from pick_place_demo.kinematics import ARM_JOINT_NAMES, HOME_JOINTS, tcp_position

PICK_OBJ_POS = [0.50, 0.00, 0.50]
PLACE_OBJ_POS = [0.00, 0.50, 0.50]


class SceneNode(Node):
    def __init__(self):
        super().__init__('scene_node')

        self._q = list(HOME_JOINTS)
        self._attached = False
        self._phase = 'HOME'
        self._object_pos = list(PICK_OBJ_POS)
        self._trail = deque(maxlen=160)

        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
        self.create_subscription(Bool, '/pick_place/object_attached', self._on_attached, 10)
        self.create_subscription(String, '/pick_place/phase', self._on_phase, 10)

        self._pub_markers = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)
        self._timer = self.create_timer(1.0 / 30.0, self._publish_scene)
        self.get_logger().info('SceneNode iniciado. Publicando /visualization_marker_array ...')

    def _on_joint_states(self, msg: JointState):
        name_to_pos = dict(zip(msg.name, msg.position))
        if all(n in name_to_pos for n in ARM_JOINT_NAMES):
            self._q = [float(name_to_pos[n]) for n in ARM_JOINT_NAMES]
            p_tcp = tcp_position(self._q)
            if self._attached:
                self._object_pos = list(p_tcp)
            self._trail.append(list(p_tcp))

    def _on_attached(self, msg: Bool):
        was_attached = self._attached
        self._attached = bool(msg.data)
        # Ao soltar na Mesa 2, encaixa exatamente sobre a superfície da Mesa 2
        if was_attached and not self._attached and self._phase in ('OPEN_GRIPPER', 'RETREAT', 'RETURN_HOME', 'DONE'):
            self._object_pos = list(PLACE_OBJ_POS)

    def _on_phase(self, msg: String):
        new_phase = msg.data
        if new_phase in ('HOME', 'RESET') and self._phase != new_phase:
            self._object_pos = list(PICK_OBJ_POS)
            self._trail.clear()
        self._phase = new_phase

    def _make_box(self, marker_id: int, ns: str, pos, size, rgba, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = stamp
        m.ns = ns
        m.id = marker_id
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = size
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def _publish_scene(self):
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()

        # Mesa 1 (Pick)
        markers.markers.append(self._make_box(
            1, 'tables', (0.50, 0.00, 0.20), (0.24, 0.40, 0.40), (0.62, 0.44, 0.26, 1.0), stamp
        ))
        # Mesa 2 (Place)
        markers.markers.append(self._make_box(
            2, 'tables', (0.00, 0.50, 0.20), (0.40, 0.24, 0.40), (0.55, 0.48, 0.34, 1.0), stamp
        ))

        # Objeto cilíndrico alvo
        cyl = Marker()
        cyl.header.frame_id = 'base_link'
        cyl.header.stamp = stamp
        cyl.ns = 'object'
        cyl.id = 10
        cyl.type = Marker.CYLINDER
        cyl.action = Marker.ADD
        cyl.pose.position.x = float(self._object_pos[0])
        cyl.pose.position.y = float(self._object_pos[1])
        cyl.pose.position.z = float(self._object_pos[2])
        cyl.pose.orientation.w = 1.0
        cyl.scale.x = 0.04  # diâmetro = 4 cm
        cyl.scale.y = 0.04
        cyl.scale.z = 0.20  # altura = 20 cm
        if self._attached:
            cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = (0.20, 0.85, 0.40, 1.0)
        else:
            cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = (0.18, 0.62, 0.98, 1.0)
        markers.markers.append(cyl)

        # Rótulos das mesas e da fase atual
        for lid, txt, pos in [
            (20, 'MESA 1 (PICK)', (0.50, 0.00, 0.05)),
            (21, 'MESA 2 (PLACE)', (0.00, 0.50, 0.05)),
            (22, f'Fase: {self._phase}', (0.20, 0.20, 0.95)),
        ]:
            t = Marker()
            t.header.frame_id = 'base_link'
            t.header.stamp = stamp
            t.ns = 'labels'
            t.id = lid
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x, t.pose.position.y, t.pose.position.z = pos
            t.pose.orientation.w = 1.0
            t.scale.z = 0.065 if lid == 22 else 0.045
            t.color.r, t.color.g, t.color.b, t.color.a = (1.0, 1.0, 1.0, 1.0)
            t.text = txt
            markers.markers.append(t)

        # Trilha 3D da trajetória percorrida pelo efetuador (TCP)
        trail = Marker()
        trail.header.frame_id = 'base_link'
        trail.header.stamp = stamp
        trail.ns = 'trajectory'
        trail.id = 30
        trail.type = Marker.LINE_STRIP
        trail.action = Marker.ADD
        trail.pose.orientation.w = 1.0
        trail.scale.x = 0.008
        trail.color.r, trail.color.g, trail.color.b, trail.color.a = (1.0, 0.78, 0.15, 0.85)
        for pt in self._trail:
            p = Point()
            p.x, p.y, p.z = float(pt[0]), float(pt[1]), float(pt[2])
            trail.points.append(p)
        markers.markers.append(trail)

        self._pub_markers.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = SceneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
