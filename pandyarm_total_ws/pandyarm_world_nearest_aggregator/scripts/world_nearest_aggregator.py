#!/usr/bin/env python3
# Author: hll <1757853547@qq.com>
import rclpy, math
from rclpy.node import Node
from std_msgs.msg import Float64, String
try:
    from prometheus_client import CollectorRegistry, Gauge, start_http_server
    _PROM=True
except Exception:
    _PROM=False

class Aggregator(Node):
    def __init__(self):
        super().__init__('pandyarm_world_nearest_aggregator')
        self.left_ns = self.declare_parameter('left_ns','/left').value
        self.right_ns = self.declare_parameter('right_ns','/right').value
        self.top_n = int(self.declare_parameter('top_n', 3).value)
        self.classes = list(self.declare_parameter('class_whitelist', ['human','table','robot','bin','conveyor','pallet','box','shelf','wall','other']).value)
        topics = dict(self.declare_parameter('topics', {}).value)
        port = int(self.declare_parameter('prometheus_port', 9118).value)
        self.classes = [str(c).lower() for c in self.classes]
        if 'other' not in self.classes:
            self.classes.append('other')

        if _PROM:
            # 将最近距离统计通过 Prometheus 对外暴露。
            self.reg = CollectorRegistry()
            from prometheus_client import Gauge, start_http_server
            self.g_min = Gauge('pandyarm_moveit_world_class_min_distance_m',
                               'Per-class minimum nearest distance (by arm)',
                               ['arm','class'], registry=self.reg)
            self.g_top = Gauge('pandyarm_moveit_world_class_top_distance_m',
                               'Per-class top-N nearest distances (by arm)',
                               ['arm','class','rank'], registry=self.reg)
            start_http_server(port, registry=self.reg)
            self.get_logger().info(f"World nearest aggregator on :{port}")

        self.state = {'left': {c: [] for c in self.classes},
                      'right': {c: [] for c in self.classes}}
        self.cur_class = {'left': 'other', 'right': 'other'}

        def subscribe_arm(arm, ns):
            # 订阅各机械臂的距离与类别话题并同步状态。
            dtopic = (ns + '/' + topics.get('nearest_distance','moveit/metrics/world_nearest_distance_m')).replace('//','/')
            ctopic = (ns + '/' + topics.get('nearest_class','moveit/metrics/world_nearest_class')).replace('//','/')
            self.create_subscription(Float64, dtopic, self._cb_distance(arm), 20)
            self.create_subscription(String, ctopic, self._cb_class(arm), 20)

        subscribe_arm('left', self.left_ns)
        subscribe_arm('right', self.right_ns)

        # 定期向指标后端刷新聚合结果。
        self.create_timer(0.5, self._publish)

    def _normalize_class(self, c):
        c = (c or 'other').strip().lower()
        return c if c in self.classes else 'other'

    def _cb_class(self, arm):
        def cb(msg: String):
            self.cur_class[arm] = self._normalize_class(msg.data)
        return cb

    def _cb_distance(self, arm):
        def cb(msg: Float64):
            d = float(msg.data)
            if math.isnan(d) or d < 0:
                return
            cls = self.cur_class[arm]
            arr = self.state[arm][cls]
            arr.append(d)
            arr.sort()
            if len(arr) > self.top_n:
                del arr[self.top_n:]
        return cb

    def _publish(self):
        if not _PROM: return
        for arm in ('left','right'):
            for cls in self.classes:
                arr = self.state[arm][cls]
                if arr:
                    self.g_min.labels(arm=arm, class=cls).set(arr[0])
                    for i in range(self.top_n):
                        val = arr[i] if i < len(arr) else float('nan')
                        self.g_top.labels(arm=arm, class=cls, rank=str(i+1)).set(val)
                else:
                    self.g_min.labels(arm=arm, class=cls).set(float('nan'))
                    for i in range(self.top_n):
                        self.g_top.labels(arm=arm, class=cls, rank=str(i+1)).set(float('nan'))

def main():
    rclpy.init(); rclpy.spin(Aggregator()); rclpy.shutdown()
if __name__=='__main__': main()
