"""
Вузол коваріацій IMU: додає точність сенсора до симульованих повідомлень IMU.

Gazebo публікує IMU з нульовими коваріаціями, і для EKF гіроскоп тоді
повністю переважив би колісну одометрію. Вузол заповнює коваріації, як це
робить справжній драйвер IMU, тому належить до стенда, а не до системи:

* angular_velocity_covariance    діагональ = sigma^2 гіроскопа
* linear_acceleration_covariance діагональ = sigma^2 акселерометра
* orientation_covariance[0] = -1 (REP 145: орієнтація не надається)

Решта повідомлення не змінюється. Значення sigma - параметри білого шуму
моделі IMU з robot_params.xacro (передає sim.launch.py).

Підписка:    /imu_raw (sensor_msgs/Imu, безпосередньо з Gazebo)
Публікація:  /imu     (sensor_msgs/Imu, з коваріаціями)
"""

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import Imu

from gnssd_tools.node_runner import run_node


def diagonal_3x3(variance):
    """Повернути матрицю 3x3 (по рядках) зі значенням `variance` на діагоналі."""
    return [variance, 0.0, 0.0,
            0.0, variance, 0.0,
            0.0, 0.0, variance]


class ImuCovarianceNode(Node):
    """Перепубліковує /imu_raw як /imu із заповненими коваріаціями."""

    def __init__(self):
        super().__init__('imu_covariance_node')

        gyro_stddev = self.required_parameter('gyro_noise_stddev')
        accel_stddev = self.required_parameter('accel_noise_stddev')

        self.angular_velocity_covariance = diagonal_3x3(gyro_stddev ** 2)
        self.linear_acceleration_covariance = diagonal_3x3(accel_stddev ** 2)

        self.publisher = self.create_publisher(Imu, 'imu', 10)
        self.create_subscription(Imu, 'imu_raw', self.on_imu, 10)

        self.get_logger().info(
            f'IMU covariance: gyro sigma {gyro_stddev} rad/s '
            f'(variance {gyro_stddev ** 2:.3e}), accel sigma {accel_stddev} m/s^2 '
            f'(variance {accel_stddev ** 2:.3e}), orientation not provided')

    def required_parameter(self, name):
        """Оголосити обов'язковий параметр типу float."""
        value = self.declare_parameter(
            name, None, ParameterDescriptor(dynamic_typing=True)).value
        if value is None:  # навмисно без default: sigma лише з robot_params.xacro
            raise ValueError(f'Parameter {name} is not set; sim.launch.py passes it '
                             'from robot_params.xacro')
        return float(value)

    def on_imu(self, msg):
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity_covariance = self.angular_velocity_covariance
        msg.linear_acceleration_covariance = self.linear_acceleration_covariance
        self.publisher.publish(msg)


def main():
    run_node(ImuCovarianceNode)


if __name__ == '__main__':
    main()
