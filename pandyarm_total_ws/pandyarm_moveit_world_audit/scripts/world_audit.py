#!/usr/bin/env python3
# Author: hll <1757853547@qq.com>
import rclpy, math, os
from rclpy.node import Node
from std_msgs.msg import Float64, String
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from moveit_msgs.msg import DisplayTrajectory, PlanningScene
_HAS=False
try:
    from moveit.core.robot_model_loader import RobotModelLoader
    from moveit.core.planning_scene import PlanningScene as MPlanningScene
    from moveit.core.robot_state import RobotState
    _HAS=True
except Exception:
    _HAS=False
try:
    import tf2_ros
    _TF=True
except Exception:
    _TF=False
try:
    import yaml as _yaml
except Exception:
    _yaml=None

def vec_len(x,y,z): return (x*x+y*y+z*z)**0.5

class WorldAudit(Node):
    def __init__(self):
        super().__init__('pandyarm_moveit_world_audit')
        self.display_topic = self.declare_parameter('display_traj_topic','/display_planned_path').value
        self.scene_topic = self.declare_parameter('planning_scene_topic','/planning_scene').value
        self.desc_param = self.declare_parameter('robot_description_param','/robot_description').value
        self.group = self.declare_parameter('group_name','arm').value
        self.label_nearest = bool(self.declare_parameter('label_nearest', True).value)
        self.ref_frame = self.declare_parameter('reference_frame','tool0').value
        self.world_frame = self.declare_parameter('world_frame','world').value
        self.class_mapping_file = self.declare_parameter('class_mapping_file','').value
        self.cls_map = {}
        if self.class_mapping_file and _yaml and os.path.isfile(self.class_mapping_file):
            try:
                # 尝试加载类别映射，使标注更加易读。
                with open(self.class_mapping_file, 'r') as f:
                    y = _yaml.safe_load(f) or {}
                    self.cls_map = {str(k):str(v) for k,v in y.get('type_key_to_class',{}).items()}
                    self.get_logger().info(f"Loaded class mapping entries: {len(self.cls_map)}")
            except Exception as e:
                self.get_logger().warn(f"Failed to load class mapping: {e}")

        pubmap = dict(self.declare_parameter('publish', {}).value)
        def mk(name, default):
            return self.create_publisher(Float64, pubmap.get(name, default), 10)
        # 输出碰撞统计与最近物体的元信息。
        self.pub_ratio = mk('world_collision_ratio','moveit/metrics/world_collision_ratio')
        self.pub_mind = mk('world_min_distance','moveit/metrics/world_min_distance')
        self.pub_chk  = mk('world_checked_waypoints','moveit/metrics/world_checked_waypoints')
        self.pub_col  = mk('world_colliding_waypoints','moveit/metrics/world_colliding_waypoints')
        self.pub_near = mk('world_nearest_distance_m','moveit/metrics/world_nearest_distance_m')
        self.pub_near_id = self.create_publisher(String, pubmap.get('world_nearest_id','moveit/metrics/world_nearest_id'), 10)
        self.pub_near_cls = self.create_publisher(String, pubmap.get('world_nearest_class','moveit/metrics/world_nearest_class'), 10)

        self.scene = None; self.model=None; self.rs=None
        self.objects = {}  # id -> (frame_id, pos(x,y,z), type_key)

        if _HAS:
            try:
                loader = RobotModelLoader(self.desc_param)
                self.model = loader.getModel()
                self.scene = MPlanningScene(self.model)
                self.rs = RobotState(self.model)
            except Exception as e:
                self.get_logger().warn(f"RobotModelLoader failed: {e}")

        # 订阅规划场景与轨迹，持续更新评估数据。
        self.create_subscription(PlanningScene, self.scene_topic, self.on_scene, 50)
        self.create_subscription(DisplayTrajectory, self.display_topic, self.on_display, 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)

        if _TF:
            self.tfbuf = tf2_ros.Buffer()
            self.tfl = tf2_ros.TransformListener(self.tfbuf, self)

    def on_scene(self, msg: PlanningScene):
        try:
            for co in msg.world.collision_objects:
                cid = co.id or "obj"
                type_key = co.type.key if co.type and co.type.key else "unknown"
                p = None; frame = co.header.frame_id or self.world_frame
                if co.primitive_poses:
                    pos = co.primitive_poses[0].position; p=(pos.x,pos.y,pos.z)
                elif co.mesh_poses:
                    pos = co.mesh_poses[0].position; p=(pos.x,pos.y,pos.z)
                if p:
                    self.objects[cid]=(frame,p,type_key)
        except Exception as e:
            self.get_logger().warn(f"Cache scene objects failed: {e}")

    def _tf_pose(self, target):
        if not _TF: return None
        try:
            tf = self.tfbuf.lookup_transform(self.world_frame, target, rclpy.time.Time())
            t = tf.transform.translation
            return (t.x,t.y,t.z)
        except Exception:
            return None

    def _map_class(self, type_key:str)->str:
        if self.cls_map:
            return self.cls_map.get(type_key, 'other')
        k = type_key.lower()
        for kw,cls in [('human','human'),('person','human'),('table','table'),('robot','robot'),
                       ('bin','bin'),('conveyor','conveyor'),('pallet','pallet'),('box','box'),
                       ('shelf','shelf'),('wall','wall')]:
            if kw in k: return cls
        return 'other'

    def on_display(self, msg: DisplayTrajectory):
        total_chk=0; total_col=0; min_d=None

        if not (_HAS and self.scene and self.rs and self.model):
            npts=0
            try:
                for t in msg.trajectory: npts += len(t.joint_trajectory.points)
            except Exception: pass
            self.pub_ratio.publish(Float64(data=0.0))
            self.pub_mind.publish(Float64(data=-1.0))
            self.pub_chk.publish(Float64(data=float(npts)))
            self.pub_col.publish(Float64(data=0.0))
        else:
            try:
                for t in msg.trajectory:
                    names = list(t.joint_trajectory.joint_names)
                    for pt in t.joint_trajectory.points:
                        total_chk += 1
                        for i,name in enumerate(names):
                            try: self.rs.setVariablePosition(name, float(pt.positions[i]))
                            except Exception: pass
                        self.rs.update()
                        d = self.scene.distanceToCollision(self.rs)
                        if min_d is None or d < min_d: min_d = d
                        if d <= 0.0: total_col += 1
            except Exception as e:
                self.get_logger().warn(f"World audit compute failed: {e}")

            self.pub_ratio.publish(Float64(data=(total_col/total_chk) if total_chk>0 else 0.0))
            self.pub_mind.publish(Float64(data=float(min_d if min_d is not None else -1.0)))
            self.pub_chk.publish(Float64(data=float(total_chk)))
            self.pub_col.publish(Float64(data=float(total_col)))

        ref = self._tf_pose(self.ref_frame)
        best=(None,None,None)
        if ref and self.objects:
            rx,ry,rz = ref
            for oid,(frame,p,type_key) in self.objects.items():
                d = vec_len(p[0]-rx,p[1]-ry,p[2]-rz)
                if best[0] is None or d<best[0]:
                    best=(d,oid,self._map_class(type_key))
        if best[0] is not None:
            self.pub_near.publish(Float64(data=float(best[0])))
            self.pub_near_id.publish(String(data=str(best[1])))
            self.pub_near_cls.publish(String(data=str(best[2])))
        else:
            self.pub_near.publish(Float64(data=float('nan')))

        da = DiagnosticArray(); da.header.stamp = self.get_clock().now().to_msg()
        st = DiagnosticStatus(); st.name="pandyarm_moveit_world_audit"; st.level=DiagnosticStatus.OK; st.message="OK"
        da.status.append(st); self.pub_diag.publish(da)

def main():
    rclpy.init(); rclpy.spin(WorldAudit()); rclpy.shutdown()
if __name__=='__main__': main()
