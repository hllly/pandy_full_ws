#!/usr/bin/env python3
# Author: hll <1757853547@qq.com>
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import TwistStamped, Twist

class RetreatExecutor(Node):
    def __init__(self):
        super().__init__('pandyarm_retreat_executor')
        servo = dict(self.declare_parameter('servo', {}).value)
        # 从 servo 配置读取撤离相关的话题与时序。
        self.left_topic = servo.get('left_twist_topic','/left/servo_node/delta_twist_cmds')
        self.right_topic= servo.get('right_twist_topic','/right/servo_node/delta_twist_cmds')
        self.rate = float(servo.get('publish_rate_hz', 50.0))
        self.duration = float(servo.get('retreat_duration_s', 2.0))
        self.sub_cmd = self.create_subscription(String, '/pandyarm/safety/command', self._cb, 10)
        self.sub_tw = self.create_subscription(Twist, '/pandyarm/safety/retreat_twist', self._cb_tw, 10)
        self.pub_left = self.create_publisher(TwistStamped, self.left_topic, 10)
        self.pub_right= self.create_publisher(TwistStamped, self.right_topic, 10)
        self.last_twist = Twist()

    def _cb_tw(self, msg: Twist):
        # 保存最近一次的 Twist，供撤离流程复用。
        self.last_twist = msg

    def _cb(self, msg: String):
        if (msg.data or '').lower() != 'retreat':
            return
        # 在设定时长内循环发布已保存的撤离指令。
        self.get_logger().warn("Executing RETREAT via servo twist")
        dt = 1.0 / max(1.0, self.rate)
        t_end = self.get_clock().now().nanoseconds/1e9 + self.duration
        while self.get_clock().now().nanoseconds/1e9 < t_end:
            ts = TwistStamped()
            ts.header.stamp = self.get_clock().now().to_msg()
            ts.twist = self.last_twist
            self.pub_left.publish(ts); self.pub_right.publish(ts)
            rclpy.spin_once(self, timeout_sec=dt)

def main():
    rclpy.init(); rclpy.spin(RetreatExecutor()); rclpy.shutdown()
if __name__=='__main__': main()
