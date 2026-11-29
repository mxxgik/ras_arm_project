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

# Posición inicial/reposo, fija en el código: se usa para reponer el brazo al
# apagarlo, y se asume que el brazo arranca (y queda) en esta posición.
INITIAL_POSE = [0.0, 0.0, 90.0]  # base, hombro, codo

JOINT_LABELS = ['la base', 'el hombro', 'el codo']  # orden = índice de articulación

# Nota al mover una articulación acoplada por la biela (hombro <-> codo): la
# traducción a ángulos de servo ocurre en el firmware (ELBOW_COUPLING), así que
# aquí siempre se manda el ángulo lógico completo de todas las articulaciones.
BIELA_NOTES = {
    1: ' - la biela hace que el servo del codo se recalcule en el firmware',
    2: ' - ángulo lógico; el firmware lo aplica compensado por el hombro',
}


class InteractiveNode(Node):
    """Lee comandos de la terminal y los publica en los tópicos del brazo."""

    def __init__(self):
        super().__init__('interactive_node')

        self.declare_parameter('num_joints', 3)
        self._num_joints = int(self.get_parameter('num_joints').value)

        self._joint_angles = list(INITIAL_POSE)
        self._gripper_state = 'close'

        self._joint_pub = self.create_publisher(
            Float32MultiArray, 'joint_cmd', 10)
        self._gripper_pub = self.create_publisher(String, 'gripper_cmd', 10)

        self.get_logger().info(
            f'Controlador interactivo listo '
            f'({self._num_joints} articulaciones, publicando en joint_cmd / gripper_cmd)')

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

    def set_joint_angle(self, index: int, angle: float) -> None:
        """Fija una sola articulación; las demás conservan su ángulo lógico."""
        self._joint_angles[index] = float(angle)

    def go_initial_pose(self) -> None:
        """Repone las articulaciones y la garra a la posición inicial (opción 4)."""
        if len(INITIAL_POSE) != self._num_joints:
            self.get_logger().warning(
                f'INITIAL_POSE tiene {len(INITIAL_POSE)} ángulos y hay '
                f'{self._num_joints} articulaciones - no se ejecuta')
            return
        self.set_joint_angles(INITIAL_POSE)
        self.publish_joints()
        self.publish_gripper('close')


def _read_single_angle(node: InteractiveNode, index: int) -> float:
    """Pide el ángulo de una sola articulación; None si la entrada no es válida."""
    raw = input(
        f'  ángulo para {JOINT_LABELS[index]} '
        f'({MIN_ANGLE:.0f}-{MAX_ANGLE:.0f}°): ')
    try:
        angle = float(raw.strip())
    except ValueError:
        print('  hay un número no válido en la entrada')
        return None
    if not MIN_ANGLE <= angle <= MAX_ANGLE:
        print(f'  ángulo {angle:g} fuera de {MIN_ANGLE:.0f}-{MAX_ANGLE:.0f}')
        return None
    return angle


def _format_joints(node: InteractiveNode) -> str:
    return ' '.join(f'{angle:g}' for angle in node.joint_angles)


def _print_menu(node: InteractiveNode) -> None:
    gripper = {'open': 'abierta', 'close': 'cerrada'}.get(
        node.gripper_state, node.gripper_state)
    print('\n=== Control del Brazo Robótico ===')
    print(f'  articulaciones: [{_format_joints(node)}]   garra: {gripper}')
    print('  [1] mover base')
    print('  [2] mover hombro')
    print('  [3] mover codo')
    print('  [4] posición inicial (reposo)')
    print('  [5] abrir garra')
    print('  [6] cerrar garra')
    print('  [q] salir')


def _menu_loop(node: InteractiveNode) -> None:
    while rclpy.ok():
        _print_menu(node)
        try:
            choice = input('> ').strip().lower()
        except EOFError:
            return

        if not rclpy.ok():
            return

        match choice:
            case '1' | '2' | '3':
                index = int(choice) - 1
                angle = _read_single_angle(node, index)
                if angle is None:
                    continue
                node.set_joint_angle(index, angle)
                node.publish_joints()
                note = BIELA_NOTES.get(index, '')
                print(f'  publicado joint_cmd [{_format_joints(node)}]{note}')
            case '4':
                node.go_initial_pose()
                print(f'  publicado joint_cmd [{_format_joints(node)}] + '
                      "gripper_cmd 'close': posición inicial")
            case '5':
                node.publish_gripper('open')
                print("  publicado gripper_cmd: 'open'")
            case '6':
                node.publish_gripper('close')
                print("  publicado gripper_cmd: 'close'")
            case 'q' | 'quit' | 'exit':
                return
            case _:
                print('  opción desconocida')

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
