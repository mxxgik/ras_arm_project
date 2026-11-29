"""Puente serial entre los tópicos de brazo de ROS 2 y la ESP32 (O3/O4).

Se suscribe a:
    joint_cmd   (std_msgs/Float32MultiArray) -> "J <grados> <grados> ...\\n"
    gripper_cmd (std_msgs/String)            -> "G open\\n" / "G close\\n"
"""

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

try:
    import serial
except ImportError:
    serial = None

RETRY_PERIOD = 2.0
CONNECT_SETTLE_TIME = 2.0  # la ESP32 se reinicia al abrirse el puerto


class SerialBridgeNode(Node):
    """Reenvía los comandos de ROS 2 al microcontrolador por un puerto serial."""

    def __init__(self):
        super().__init__('serial_bridge_node')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('joint_count', 3)

        self._port = self.get_parameter('port').value
        self._baud_rate = int(self.get_parameter('baud_rate').value)
        self._joint_count = int(self.get_parameter('joint_count').value)

        self._serial = None
        self._retry_timer = None

        self.create_subscription(
            Float32MultiArray, 'joint_cmd', self._on_joint_cmd, 10)
        self.create_subscription(
            String, 'gripper_cmd', self._on_gripper_cmd, 10)

        self._connect()

    # ------------------------------------------------------------------ #
    # gestión de la conexión
    # ------------------------------------------------------------------ #
    def _connect(self) -> None:
        if self._serial is not None and self._serial.is_open:
            return
        if serial is None:
            self.get_logger().error(
                'pyserial no está instalado - '
                'ejecuta: sudo apt install python3-serial')
            return
        try:
            self._serial = serial.Serial(
                self._port, self._baud_rate, timeout=1.0)
            time.sleep(CONNECT_SETTLE_TIME)  # esperar el reinicio automático
            self._serial.reset_input_buffer()
        except Exception as exc:  # serial.SerialException y errores del SO
            self._serial = None
            self.get_logger().warning(
                f'no se puede abrir {self._port}: {exc} '
                f'- reintentando cada {RETRY_PERIOD:.0f} s',
                throttle_duration_sec=5.0)
            self._start_retry_timer()
            return

        if self._retry_timer is not None:
            self._retry_timer.cancel()
            self._retry_timer = None
        self.get_logger().info(
            f'enlace serial abierto en {self._port} @ {self._baud_rate} baudios')

    def _start_retry_timer(self) -> None:
        if self._retry_timer is None:
            self._retry_timer = self.create_timer(
                RETRY_PERIOD, self._connect)

    def _send(self, line: str) -> bool:
        if self._serial is None:
            self.get_logger().warning(
                'enlace serial caído - comando descartado',
                throttle_duration_sec=5.0)
            return False
        try:
            self._serial.write(line.encode('ascii'))
            return True
        except Exception as exc:
            self.get_logger().error(
                f'falló la escritura serial: {exc} - reconectando')
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None
            self._start_retry_timer()
            return False

    # ------------------------------------------------------------------ #
    # callbacks de los tópicos
    # ------------------------------------------------------------------ #
    def _on_joint_cmd(self, msg: Float32MultiArray) -> None:
        if len(msg.data) != self._joint_count:
            self.get_logger().warning(
                f'joint_cmd trae {len(msg.data)} valores, '
                f'se esperaban {self._joint_count}')
        angles = ' '.join(f'{float(angle):.1f}' for angle in msg.data)
        if self._send(f'J {angles}\n'):
            self.get_logger().info(f'-> J {angles}')

    def _on_gripper_cmd(self, msg: String) -> None:
        state = msg.data.strip().lower()
        if state not in ('open', 'close'):
            self.get_logger().warning(
                f"se ignora gripper_cmd '{msg.data}' "
                "(se espera 'open' o 'close')")
            return
        if self._send(f'G {state}\n'):
            self.get_logger().info(f'-> G {state}')


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
