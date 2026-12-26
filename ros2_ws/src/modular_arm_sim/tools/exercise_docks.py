"""Run both exchange directions on a fresh workcell with demo:=false."""
import time
import rclpy
from rclpy.duration import Duration
from modular_arm_sim.sequence import PickPlace
from modular_arm_sim.docking import DOCKS


class ExchangeTest(PickPlace):
    def run(self):
        try:
            if not self.trajectory.wait_for_server(timeout_sec=120):
                raise TimeoutError('Missing arm controller')
            deadline = time.monotonic() + 30
            while self.joints is None:
                if time.monotonic() > deadline:
                    raise TimeoutError('Missing joint feedback')
                time.sleep(.05)
            for name, yaw in DOCKS.items():
                self.exchange(name, yaw)
                self.exchange(name, yaw, returning=True)
            self.get_clock().sleep_for(Duration(seconds=3.))
            self.get_logger().info('Both exchange cycles completed')
        except Exception as exc:
            self.get_logger().error(str(exc))
            self.failed = True
        finally:
            self.stop_event.set()


if __name__ == '__main__':
    rclpy.init()
    node = ExchangeTest()
    while not node.stop_event.is_set():
        rclpy.spin_once(node, timeout_sec=.1)
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(int(getattr(node, 'failed', False)))
