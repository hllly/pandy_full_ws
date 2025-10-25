#!/usr/bin/env python3
# Author: hll <1757853547@qq.com>
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

MAP = {
    'sampling_efficiency_pct':'planner/sampling_efficiency_pct',
    'collision_checks':'planner/collision_checks',
    'states_evaluated':'planner/states_evaluated',
    'expansions':'planner/expansions',
    'path_cost':'planner/path_cost',
}

class Bridge(Node):
    def __init__(self):
        super().__init__('pandyarm_planner_stats_bridge')
        self.subs = []
        self.pubs = {}
        # 将规划器统计数据转发到 MoveIt 指标命名空间。
        for k,rel in MAP.items():
            src = f"planner/stats/{k}"
            dst = f"moveit/metrics/{rel}"
            self.pubs[k]= self.create_publisher(Float64, dst, 10)
            self.subs.append(self.create_subscription(Float64, src, self._cb(k), 10))
    def _cb(self, key):
        def cb(msg: Float64):
            self.pubs[key].publish(msg)
        return cb

def main():
    rclpy.init(); rclpy.spin(Bridge()); rclpy.shutdown()
if __name__=='__main__': main()
