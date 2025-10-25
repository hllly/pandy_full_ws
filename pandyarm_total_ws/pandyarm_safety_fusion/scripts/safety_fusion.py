#!/usr/bin/env python3
# Author: hll <1757853547@qq.com>
import rclpy, math, struct
from rclpy.node import Node
from std_msgs.msg import Float64, String
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import PointCloud2

def clamp(x, a, b): return a if x<a else b if x>b else x

class SafetyFusion(Node):
    def __init__(self):
        super().__init__('pandyarm_safety_fusion')
        inp = dict(self.declare_parameter('inputs', {}).value)
        prm = dict(self.declare_parameter('params', {}).value)
        wts = dict(self.declare_parameter('weights', {}).value)

        # 配置融合算法使用的输入话题与阈值。
        self.topic_near = inp.get('nearest_distance_topic', 'moveit/metrics/world_nearest_distance_m')
        self.topic_twist = inp.get('ee_twist_topic', 'servo_node/delta_twist_cmds')
        self.topic_pc = inp.get('pointcloud_topic', '/camera/depth/points')

        self.max_d = float(prm.get('max_considered_distance', 2.0))
        self.min_v = float(prm.get('min_approach_speed', 0.01))
        self.roi = [float(x) for x in prm.get('occlusion_roi', [-0.2,0.2,0.3,1.2])]

        self.w_distance = float(wts.get('w_distance',0.5))
        self.w_ttc = float(wts.get('w_ttc',0.3))
        self.w_occlusion = float(wts.get('w_occlusion',0.2))

        self.near = float('inf'); self.vmag = 0.0; self.occl=0.0
        # 发布融合后的风险指标与推荐动作。
        self.pub_ttc = self.create_publisher(Float64, 'safety/ttc_s', 10)
        self.pub_occl= self.create_publisher(Float64, 'safety/occlusion_pct', 10)
        self.pub_risk= self.create_publisher(Float64, 'safety/risk_score', 10)
        self.pub_act = self.create_publisher(String, 'safety/recommended_action', 10)

        # 订阅距离、速度与感知等数据源。
        self.create_subscription(Float64, self.topic_near, self._cb_near, 10)
        self.create_subscription(TwistStamped, self.topic_twist, self._cb_twist, 10)
        self.create_subscription(PointCloud2, self.topic_pc, self._cb_pc, 5)

        # 以固定频率执行风控计算。
        self.create_timer(0.1, self._tick)

    def _cb_near(self, msg: Float64): self.near = float(msg.data)
    def _cb_twist(self, msg: TwistStamped):
        t=msg.twist
        self.vmag = (t.linear.x**2 + t.linear.y**2 + t.linear.z**2) ** 0.5
    def _cb_pc(self, msg: PointCloud2):
        try:
            x_off = next(f.offset for f in msg.fields if f.name=='x')
            z_off = next(f.offset for f in msg.fields if f.name=='z')
            step = msg.point_step
            data = msg.data
            count = 0; roi_ok=0; roi_total=0
            for i in range(0, len(data), step):
                if i+z_off+4 > len(data): break
                x = struct.unpack_from('f', data, i+x_off)[0]
                z = struct.unpack_from('f', data, i+z_off)[0]
                if math.isfinite(x) and math.isfinite(z) and z>0:
                    if self.roi[0] <= x <= self.roi[1] and self.roi[2] <= z <= self.roi[3]:
                        roi_ok += 1
                    roi_total += 1
                count += 1
                if count>20000: break
            self.occl = 100.0 * (1.0 - (roi_ok/max(1,roi_total)))
        except Exception:
            pass

    def _tick(self):
        v = max(self.vmag, self.min_v)
        ttc = self.near / v if math.isfinite(self.near) else float('inf')
        self.pub_ttc.publish(Float64(data=float(ttc)))
        self.pub_occl.publish(Float64(data=float(self.occl)))
        d_score = 1.0 - max(0.0, min(1.0, self.near / self.max_d))
        ttc_score = max(0.0, min(1.0, 1.0 / max(1e-6, ttc*self.min_v))) if math.isfinite(ttc) else 1.0
        occl_score = max(0.0, min(1.0, self.occl/100.0))
        risk = self.w_distance*d_score + self.w_ttc*ttc_score + self.w_occlusion*occl_score
        self.pub_risk.publish(Float64(data=float(risk)))
        action = 'none'
        if risk > 0.8: action='estop'
        elif risk > 0.6: action='soft_stop'
        elif risk > 0.4: action='retreat'
        self.pub_act.publish(String(data=action))

def main():
    rclpy.init(); rclpy.spin(SafetyFusion()); rclpy.shutdown()
if __name__=='__main__': main()
