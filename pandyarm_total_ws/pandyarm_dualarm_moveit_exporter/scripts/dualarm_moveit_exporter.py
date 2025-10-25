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

BASIC_METRICS = {
    'planning_time_ms': 'pandyarm_moveit_planning_time_ms',
    'planning_success': 'pandyarm_moveit_planning_success',
    'trajectory_length': 'pandyarm_moveit_traj_length',
    'trajectory_smoothness': 'pandyarm_moveit_traj_smoothness',
    'servo_rate_hz': 'pandyarm_moveit_servo_rate_hz',
    'servo_saturation_pct': 'pandyarm_moveit_servo_saturation_pct',
    'collision_ratio': 'pandyarm_moveit_collision_ratio',
    'min_distance': 'pandyarm_moveit_min_distance',
    'checked_waypoints': 'pandyarm_moveit_checked_waypoints',
    'colliding_waypoints': 'pandyarm_moveit_colliding_waypoints',
    'world_collision_ratio': 'pandyarm_moveit_world_collision_ratio',
    'world_min_distance': 'pandyarm_moveit_world_min_distance',
    'world_checked_waypoints': 'pandyarm_moveit_world_checked_waypoints',
    'world_colliding_waypoints': 'pandyarm_moveit_world_colliding_waypoints',
    'planner_sampling_efficiency_pct': 'pandyarm_moveit_planner_sampling_efficiency_pct',
    'planner_collision_checks': 'pandyarm_moveit_planner_collision_checks',
    'planner_states_evaluated': 'pandyarm_moveit_planner_states_evaluated',
    'planner_expansions': 'pandyarm_moveit_planner_expansions',
    'planner_path_cost': 'pandyarm_moveit_planner_path_cost',
}

class DualArmMoveItExporter(Node):
    def __init__(self):
        super().__init__('pandyarm_dualarm_moveit_exporter')
        self.left_ns  = self.declare_parameter('left_ns','/left').value
        self.right_ns = self.declare_parameter('right_ns','/right').value
        topics = dict(self.declare_parameter('topics', {}).value)
        port = int(self.declare_parameter('prometheus.port', 9117).value)

        if _PROM:
            # 在可用时将 MoveIt 指标注册到 Prometheus。
            self.reg = CollectorRegistry()
            from prometheus_client import Gauge, start_http_server
            self.g = { k: Gauge(v, v, ['arm'], registry=self.reg) for k,v in BASIC_METRICS.items() }
            self.g_near = Gauge('pandyarm_moveit_world_nearest_distance_m',
                                'Nearest obstacle distance (approx)',
                                ['arm','obstacle_id','obstacle_class'], registry=self.reg)
            start_http_server(port, registry=self.reg)
            self.get_logger().info(f"DualArm MoveIt exporter on :{port}")

        self.subs = []
        # 为左右两臂订阅全部的标量指标。
        for key in BASIC_METRICS.keys():
            rel = topics.get(key, f"moveit/metrics/{key}")
            self.subs.append(self.create_subscription(Float64, (self.left_ns+'/'+rel).replace('//','/'), self._cb_basic('left', key), 10))
            self.subs.append(self.create_subscription(Float64, (self.right_ns+'/'+rel).replace('//','/'), self._cb_basic('right', key), 10))

        self.state = { 'left': {'id':'unknown','cls':'unknown','dist': None},
                       'right': {'id':'unknown','cls':'unknown','dist': None} }
        # 跟踪最近障碍物的详细信息并作为整体输出。
        for side in ('left','right'):
            self.subs.append(self.create_subscription(String, (getattr(self, side+'_ns') + '/' + topics.get('world_nearest_id','moveit/metrics/world_nearest_id')).replace('//','/'),
                               self._cb_id(side), 10))
            self.subs.append(self.create_subscription(String, (getattr(self, side+'_ns') + '/' + topics.get('world_nearest_class','moveit/metrics/world_nearest_class')).replace('//','/'),
                               self._cb_cls(side), 10))
            self.subs.append(self.create_subscription(Float64, (getattr(self, side+'_ns') + '/' + topics.get('world_nearest_distance_m','moveit/metrics/world_nearest_distance_m')).replace('//','/'),
                               self._cb_dist(side), 10))

    def _cb_basic(self, arm, key):
        def cb(msg: Float64):
            if _PROM and key in self.g:
                self.g[key].labels(arm=arm).set(float(msg.data))
        return cb
    def _cb_id(self, arm):
        def cb(msg: String):
            self.state[arm]['id'] = msg.data or 'unknown'
            self._flush_near(arm)
        return cb
    def _cb_cls(self, arm):
        def cb(msg: String):
            self.state[arm]['cls'] = msg.data or 'unknown'
            self._flush_near(arm)
        return cb
    def _cb_dist(self, arm):
        def cb(msg: Float64):
            self.state[arm]['dist'] = float(msg.data)
            self._flush_near(arm)
        return cb
    def _flush_near(self, arm):
        if not _PROM: return
        st = self.state[arm]
        if st['dist'] is None or math.isnan(st['dist']): return
        self.g_near.labels(arm=arm, obstacle_id=st['id'], obstacle_class=st['cls']).set(st['dist'])

def main():
    rclpy.init(); rclpy.spin(DualArmMoveItExporter()); rclpy.shutdown()
if __name__=='__main__': main()
