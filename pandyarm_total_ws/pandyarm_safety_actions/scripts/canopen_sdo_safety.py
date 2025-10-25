#!/usr/bin/env python3
# Author: hll <1757853547@qq.com>
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
try:
    from canopen_interfaces.srv import COWrite
    _HAS_CO = True
except Exception:
    _HAS_CO = False

class CanopenSdoSafety(Node):
    def __init__(self):
        super().__init__('pandyarm_canopen_sdo_safety')
        cfg = dict(self.declare_parameter('canopen', {}).value)
        # 缓存 SDO 参数，避免重复计算写入目标。
        self.enable = bool(cfg.get('enable', False))
        self.nodes = list(cfg.get('nodes', []))
        self.prefix = str(cfg.get('service_ns_prefix', '/device'))
        self.estop = dict(cfg.get('estop', {}))
        self.soft  = dict(cfg.get('soft_stop', {}))

        self.sub = self.create_subscription(String, '/pandyarm/safety/command', self._cb, 10)
        if self.enable and not _HAS_CO:
            self.get_logger().warn("ros2_canopen not found (canopen_interfaces). SDO safety disabled.")

    def _do_write(self, node_id, index, subindex, value_u32):
        # 发送单次 SDO 写入，并在缺少 canopen 支持时及时返回。
        if not _HAS_CO or not self.enable: return
        name = f"{self.prefix}{node_id}/sdo_write"
        cli = self.create_client(COWrite, name)
        if not cli.service_is_ready():
            cli.wait_for_service(timeout_sec=0.05)
        req = COWrite.Request()
        req.index = int(index)
        req.subindex = int(subindex)
        req.data = int(value_u32)
        try:
            cli.call_async(req)
        except Exception as e:
            self.get_logger().warn(f"SDO write failed for {name}: {e}")

    def _cb(self, msg: String):
        # 将安全指令映射到对应的 SDO 写入配置。
        if not self.enable or not _HAS_CO: return
        cmd = (msg.data or '').lower()
        if cmd == 'estop':
            idx = int(self.estop.get('index', 0x6050)); sub = int(self.estop.get('subindex', 0)); val = int(self.estop.get('value_u32', 1))
            for nid in self.nodes: self._do_write(nid, idx, sub, val)
        elif cmd == 'soft_stop':
            idx = int(self.soft.get('index', 0x6050)); sub = int(self.soft.get('subindex', 0)); val = int(self.soft.get('value_u32', 2))
            for nid in self.nodes: self._do_write(nid, idx, sub, val)

def main():
    rclpy.init(); rclpy.spin(CanopenSdoSafety()); rclpy.shutdown()
if __name__=='__main__': main()
