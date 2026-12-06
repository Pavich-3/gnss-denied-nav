"""
Скриптовий оператор: виконує відновлення, яке зробив би оператор після недійсної корекції (стенд).

Використовується в експериментах із відновлення. Чекає, доки sensor_monitor
не позначить корекцію недійсною (/correction_valid false), потім ще
`reaction_delay` секунд (час реакції людини) і просить map_manager_node
перейти в `recovery_mode` на останній контрольній копії карти з use_base_pose:
  localization  локалізація на контрольній копії
  mapping       продовження картографування з контрольної копії
Те саме оператор міг би зробити через `ros2 service call`. Діє один раз за запуск.

Підписка:  /correction_valid (std_msgs/Bool, transient local)
Виклики:   /map_manager_node/set_mode (gnssd_interfaces/SetMode)
"""

from gnssd_interfaces.srv import SetMode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from gnssd_tools.node_runner import run_node


class ScriptedOperatorNode(Node):
    """Після тривоги INVALID перемикає на останню контрольну копію карти."""

    def __init__(self):
        super().__init__('scripted_operator_node')
        self.reaction_delay = self.declare_parameter('reaction_delay', 3.0).value
        self.map_name = self.declare_parameter('map_name', 'last_checkpoint').value
        self.recovery_mode = self.declare_parameter('recovery_mode', 'localization').value
        self.client = self.create_client(SetMode, '/map_manager_node/set_mode')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/correction_valid', self.on_valid, latched)
        self.timer = None
        self.done = False

    def on_valid(self, msg):
        if msg.data or self.timer is not None or self.done:
            return
        self.get_logger().info(f'Correction INVALID: switching to {self.recovery_mode} in '
                               f'{self.reaction_delay} s')
        self.timer = self.create_timer(self.reaction_delay, self.act)

    def act(self):
        self.timer.cancel()
        self.done = True
        request = SetMode.Request(mode=self.recovery_mode, map_name=self.map_name,
                                  use_base_pose=True)
        future = self.client.call_async(request)
        future.add_done_callback(
            lambda f: self.get_logger().info(f'set_mode answered: {f.result().success}, '
                                             f'"{f.result().message}"'))


def main():
    run_node(ScriptedOperatorNode)


if __name__ == '__main__':
    main()
