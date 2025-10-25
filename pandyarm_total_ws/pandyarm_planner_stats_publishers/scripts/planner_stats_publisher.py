#!/usr/bin/env python3
# Author: hll <1757853547@qq.com>
import rclpy, argparse
from rclpy.node import Node
from std_msgs.msg import Float64
class Pub(Node):
    def __init__(self, base, vals):
        super().__init__('planner_stats_publisher')
        # 按命名空间创建规划器指标的发布者。
        self.pub = {k: self.create_publisher(Float64, f"{base}/{k}", 10) for k in vals.keys()}
        self.vals = vals
        # 周期性发送最新的规划器指标。
        self.create_timer(0.5, self._tick)
    def _tick(self):
        for k,v in self.vals.items():
            self.pub[k].publish(Float64(data=float(v)))
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--base', default='planner/stats')
    parser.add_argument('--sampling', type=float, default=80.0)
    parser.add_argument('--checks', type=float, default=100)
    parser.add_argument('--states', type=float, default=300)
    parser.add_argument('--expansions', type=float, default=150)
    parser.add_argument('--cost', type=float, default=1.0)
    args = parser.parse_args()
    vals = {
        'sampling_efficiency_pct': args.sampling,
        'collision_checks': args.checks,
        'states_evaluated': args.states,
        'expansions': args.expansions,
        'path_cost': args.cost,
    }
    rclpy.init(); rclpy.spin(Pub(args.base, vals)); rclpy.shutdown()
if __name__=='__main__': main()
