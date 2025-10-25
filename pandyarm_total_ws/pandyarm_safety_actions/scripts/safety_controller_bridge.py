#!/usr/bin/env python3
# Author: hll <1757853547@qq.com>
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from controller_manager_msgs.srv import SwitchController

class SafetyControllerBridge(Node):
    def __init__(self):
        super().__init__('pandyarm_safety_controller_bridge')
        cfg = dict(self.declare_parameter('controllers', {}).value)
        # 缓存各类安全场景需要用到的控制器名称。
        self.stop_soft = list(cfg.get('stop_on_soft', []))
        self.stop_estop= list(cfg.get('stop_on_estop', []))
        self.start_hold= list(cfg.get('start_hold', []))
        self.strict = int(cfg.get('strictness', 2))
        self.timeout_s = float(cfg.get('timeout_s', 1.0))
        self.cli_switch = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self.sub = self.create_subscription(String, '/pandyarm/safety/command', self._cb, 10)

    def _switch(self, to_start, to_stop):
        # 统一封装开关请求，确保超时与严格度配置一致。
        if not self.cli_switch.service_is_ready():
            self.cli_switch.wait_for_service(timeout_sec=0.5)
        req = SwitchController.Request()
        req.start_controllers = to_start
        req.stop_controllers = to_stop
        req.strictness = self.strict
        req.timeout.sec = int(self.timeout_s)
        req.timeout.nanosec = int((self.timeout_s - int(self.timeout_s)) * 1e9)
        try:
            self.cli_switch.call_async(req)
        except Exception as e:
            self.get_logger().warn(f"SwitchController call failed: {e}")

    def _cb(self, msg: String):
        # 解析上层安全指令并触发相应的控制器切换。
        cmd = (msg.data or '').lower()
        if cmd == 'soft_stop':
            self.get_logger().warn("SOFT STOP: stopping movement and switching to hold")
            self._switch(self.start_hold, self.stop_soft)
        elif cmd == 'estop':
            self.get_logger().error("ESTOP: stopping all and switching to hold (if available)")
            self._switch(self.start_hold, self.stop_estop)
        elif cmd == 'retreat':
            self.get_logger().info("RETREAT requested (twist executor will act)")

def main():
    rclpy.init(); rclpy.spin(SafetyControllerBridge()); rclpy.shutdown()
if __name__=='__main__': main()
