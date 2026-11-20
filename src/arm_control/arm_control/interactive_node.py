"""Controlador interactivo por terminal para el brazo robótico (objetivos O1 y O2).

Publica:
    joint_cmd   (std_msgs/Float32MultiArray)  ángulos de las articulaciones en grados
    gripper_cmd (std_msgs/String)             'open' o 'close'
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

MIN_ANGLE = 0.0
MAX_ANGLE = 180.0


class InteractiveNode(Node):
    """Lee comandos de la terminal y los publica en los tópicos del brazo."""

    def __init__(self):
        super().__init__('interactive_node')

        self.declare_parameter('num_joints', 3)
        self.declare_parameter('initial_angle', 90.0)

        self._num_joints = int(self.get_parameter('num_joints').value)
        initial = float(self.get_parameter('initial_angle').value)

        self._joint_angles = [initial] * self._num_joints
        self._gripper_state = 'close'

        self._joint_pub = self.create_publisher(
            Float32MultiArray, 'joint_cmd', 10)
        self._gripper_pub = self.create_publisher(String, 'gripper_cmd', 10)

        self.get_logger().info(
            f'Interactive controller ready '
            f'({self._num_joints} joints, publishing on joint_cmd / gripper_cmd)')

    @property
    def num_joints(self) -> int:
        return self._num_joints

    @property
    def joint_angles(self) -> list:
        return list(self._joint_angles)

    @property
    def gripper_state(self) -> str:
        return self._gripper_state

    def publish_joints(self) -> None:
        """Envía el vector completo de articulaciones (objetivo O1)."""
        msg = Float32MultiArray()
        msg.data = [float(angle) for angle in self._joint_angles]
        self._joint_pub.publish(msg)

    def publish_gripper(self, state: str) -> None:
        """Envía 'open' o 'close' (objetivo O2)."""
        msg = String()
        msg.data = state
        self._gripper_pub.publish(msg)
        self._gripper_state = state

    def set_joint_angles(self, angles: list) -> None:
        self._joint_angles = list(angles)


def _read_joint_angles(node: InteractiveNode) -> list:
    """Pide un ángulo por articulación; devuelve None si la entrada no es válida."""
    raw = input(
        f'  enter {node.num_joints} angles in degrees '
        f'({MIN_ANGLE:.0f}-{MAX_ANGLE:.0f}), space separated: ')
    parts = raw.split()
    if len(parts) != node.num_joints:
        print(f'  expected {node.num_joints} values, got {len(parts)}')
        return None
    try:
        angles = [float(part) for part in parts]
    except ValueError:
        print('  invalid number in input')
        return None
    for angle in angles:
        if not MIN_ANGLE <= angle <= MAX_ANGLE:
            print(f'  angle {angle:g} outside {MIN_ANGLE:.0f}-{MAX_ANGLE:.0f}')
            return None
    return angles


def _print_menu(node: InteractiveNode) -> None:
    angles = ' '.join(f'{angle:.0f}' for angle in node.joint_angles)
    print('\n=== Robotic Arm Control ===')
    print(f'  joints: [{angles}]   gripper: {node.gripper_state}')
    print('  [1] set joint angles')
    print('  [2] open gripper')
    print('  [3] close gripper')
    print('  [q] quit')


def _menu_loop(node: InteractiveNode) -> None:
    while rclpy.ok():
        _print_menu(node)
        try:
            choice = input('> ').strip().lower()
        except EOFError:
            return

        if not rclpy.ok():
            return

        if choice == '1':
            angles = _read_joint_angles(node)
            if angles is None:
                continue
            node.set_joint_angles(angles)
            node.publish_joints()
            print('  published joint_cmd')
        elif choice == '2':
            node.publish_gripper('open')
            print("  published gripper_cmd: 'open'")
        elif choice == '3':
            node.publish_gripper('close')
            print("  published gripper_cmd: 'close'")
        elif choice in ('q', 'quit', 'exit'):
            return
        else:
            print('  unknown option')

        rclpy.spin_once(node, timeout_sec=0.0)


def main(args=None):
    rclpy.init(args=args)
    node = InteractiveNode()
    try:
        _menu_loop(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
