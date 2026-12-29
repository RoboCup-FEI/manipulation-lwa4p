"""Run the gripper adapter."""

from manipulation_isaac_sim.gripper_adapter_ros import GripperAdapter
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor


def main() -> None:
    rclpy.init()
    try:
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(GripperAdapter())
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
