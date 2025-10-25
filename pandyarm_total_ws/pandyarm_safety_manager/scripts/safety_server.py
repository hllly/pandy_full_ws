#!/usr/bin/env python3
# Author: hll <1757853547@qq.com>
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import String, Bool
from geometry_msgs.msg import Twist

class SafetyServer(Node):
    def __init__(self):
        super().__init__('pandyarm_safety_server')
        # 发布安全系统共享的指令与状态。
        self.pub_cmd = self.create_publisher(String, '/pandyarm/safety/command', 10)
        self.pub_estop = self.create_publisher(Bool, '/pandyarm/safety/estop', 10)
        self.pub_retreat = self.create_publisher(Twist, '/pandyarm/safety/retreat_twist', 10)

        # 暴露上层可调用的 Trigger 服务接口。
        self.s_soft = self.create_service(Trigger, '/safety/soft_stop', self.on_soft)
        self.s_estop = self.create_service(Trigger, '/safety/estop', self.on_estop)
        self.s_retreat = self.create_service(Trigger, '/safety/retreat', self.on_retreat)

    def on_soft(self, req, resp):
        self.pub_cmd.publish(String(data='soft_stop'))
        resp.success = True; resp.message = 'soft_stop issued'; return resp

    def on_estop(self, req, resp):
        self.pub_cmd.publish(String(data='estop'))
        self.pub_estop.publish(Bool(data=True))
        resp.success = True; resp.message = 'estop issued'; return resp

    def on_retreat(self, req, resp):
        tw = Twist(); tw.linear.z = -0.05
        self.pub_retreat.publish(tw)
        self.pub_cmd.publish(String(data='retreat'))
        resp.success = True; resp.message = 'retreat issued'; return resp

def main():
    rclpy.init(); rclpy.spin(SafetyServer()); rclpy.shutdown()
if __name__=='__main__': main()
