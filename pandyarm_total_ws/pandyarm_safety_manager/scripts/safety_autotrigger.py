#!/usr/bin/env python3
# Author: hll <1757853547@qq.com>
import rclpy, math
from rclpy.node import Node
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

class SafetyAuto(Node):
    def __init__(self):
        super().__init__('pandyarm_safety_autotrigger')
        th = dict(self.declare_parameter('thresholds', {}).value)
        tp = dict(self.declare_parameter('topics', {}).value)
        # 定义触发各类安全动作的阈值。
        self.TH_HUMAN = float(th.get('human_min_m', 0.6))
        self.TH_WORLD = float(th.get('world_min_m', 0.10))
        self.TH_TTC   = float(th.get('ttc_s', 1.0))
        self.TH_OCCL  = float(th.get('occlusion_pct', 60.0))

        self.topic_near_cls = tp.get('world_nearest_class', 'moveit/metrics/world_nearest_class')
        self.topic_near_d   = tp.get('world_nearest_distance_m', 'moveit/metrics/world_nearest_distance_m')
        self.topic_min_d    = tp.get('world_min_distance', 'moveit/metrics/world_min_distance')
        self.topic_ttc      = tp.get('ttc_s', 'safety/ttc_s')
        self.topic_occl     = tp.get('occlusion_pct', 'safety/occlusion_pct')

        self.cur = {'cls':'other', 'near': float('inf'), 'min': float('inf'), 'ttc': float('inf'), 'occl': 0.0}

        # 订阅距离、TTC 与遮挡等安全信号。
        self.create_subscription(String, self.topic_near_cls, self._cb_cls, 10)
        self.create_subscription(Float64, self.topic_near_d, self._cb_near, 10)
        self.create_subscription(Float64, self.topic_min_d, self._cb_min, 10)
        self.create_subscription(Float64, self.topic_ttc, self._cb_ttc, 10)
        self.create_subscription(Float64, self.topic_occl, self._cb_occl, 10)

        self.cli_soft = self.create_client(Trigger, '/safety/soft_stop')
        self.cli_estop = self.create_client(Trigger, '/safety/estop')
        self.cli_retreat = self.create_client(Trigger, '/safety/retreat')
        # 以周期性检查的方式触发对应的服务调用。
        self.timer = self.create_timer(0.1, self._tick)

    def _cb_cls(self, msg: String): self.cur['cls'] = (msg.data or 'other').lower()
    def _cb_near(self, msg: Float64): self.cur['near'] = float(msg.data)
    def _cb_min(self, msg: Float64): self.cur['min'] = float(msg.data)
    def _cb_ttc(self, msg: Float64): self.cur['ttc'] = float(msg.data)
    def _cb_occl(self, msg: Float64): self.cur['occl'] = float(msg.data)

    def _call(self, client):
        if not client.service_is_ready():
            client.wait_for_service(timeout_sec=0.1)
        req = Trigger.Request()
        try:
            client.call_async(req)
        except Exception:
            pass

    def _tick(self):
        if self.cur['min'] <= 0.0:
            self._call(self.cli_estop); return
        if self.cur['cls']=='human' and self.cur['near'] < self.TH_HUMAN:
            self._call(self.cli_soft); return
        if math.isfinite(self.cur['ttc']) and self.cur['ttc'] < self.TH_TTC:
            self._call(self.cli_soft); return
        if self.cur['occl'] >= self.TH_OCCL:
            self._call(self.cli_retreat); return

def main():
    rclpy.init(); rclpy.spin(SafetyAuto()); rclpy.shutdown()
if __name__=='__main__': main()
