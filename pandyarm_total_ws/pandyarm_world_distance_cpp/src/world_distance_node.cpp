// Author: hll <1757853547@qq.com>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <collision_detection/collision_common.h>
#include <limits>
#include <string>
#include <vector>
#include <unordered_map>
#include <fstream>
#include <yaml-cpp/yaml.h>

class WorldDistanceNode : public rclcpp::Node {
public:
  WorldDistanceNode(): Node("pandyarm_world_distance_cpp") {
    // 声明决定话题选择与语义映射的参数。
    display_topic_ = this->declare_parameter<std::string>("display_traj_topic", "/display_planned_path");
    publish_ns_ = this->declare_parameter<std::string>("publish_ns", "");
    mapping_yaml_ = this->declare_parameter<std::string>("class_mapping_yaml", "");

    // 在提供 YAML 文件时尝试加载类别映射表。
    if (!mapping_yaml_.empty()){
      try{
        YAML::Node root = YAML::LoadFile(mapping_yaml_);
        if (root["type_key_to_class"]){
          for (auto it : root["type_key_to_class"]) {
            class_map_[it.first.as<std::string>()] = it.second.as<std::string>();
          }
          RCLCPP_INFO(get_logger(), "Loaded class mapping entries: %zu", class_map_.size());
        }
      }catch(const std::exception& e){
        RCLCPP_WARN(get_logger(), "Failed to load YAML mapping: %s", e.what());
      }
    }

    std::string ns = publish_ns_;
    if (!ns.empty() && ns.back()!='/') ns += "/";

    // 发布距离指标和最近物体的概要信息。
    pub_min_ = this->create_publisher<std_msgs::msg::Float64>(ns + "moveit/metrics/world_min_distance", 10);
    pub_ratio_= this->create_publisher<std_msgs::msg::Float64>(ns + "moveit/metrics/world_collision_ratio", 10);
    pub_near_d_ = this->create_publisher<std_msgs::msg::Float64>(ns + "moveit/metrics/world_nearest_distance_m", 10);
    pub_near_id_ = this->create_publisher<std_msgs::msg::String>(ns + "moveit/metrics/world_nearest_id", 10);
    pub_near_cls_ = this->create_publisher<std_msgs::msg::String>(ns + "moveit/metrics/world_nearest_class", 10);

    // 监视规划场景更新以复用最新的世界状态。
    psm_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>("robot_description");
    if (psm_->getPlanningScene()) {
      psm_->startSceneMonitor();
      psm_->startWorldGeometryMonitor();
      psm_->startStateMonitor();
      RCLCPP_INFO(get_logger(), "PlanningSceneMonitor started.");
    } else {
      RCLCPP_WARN(get_logger(), "PlanningSceneMonitor could not be created (robot_description missing?)");
    }

    // 订阅规划轨迹以评估碰撞裕量。
    sub_ = this->create_subscription<moveit_msgs::msg::DisplayTrajectory>(display_topic_, 10,
      std::bind(&WorldDistanceNode::onDisplay, this, std::placeholders::_1));
  }

private:
  std::string mapClass(const std::string& key) const {
    auto it = class_map_.find(key);
    if (it!=class_map_.end()) return it->second;
    std::string k=key; for (auto& c:k) c=std::tolower(c);
    if (k.find("human")!=std::string::npos || k.find("person")!=std::string::npos || k.find("worker")!=std::string::npos) return "human";
    if (k.find("table")!=std::string::npos || k.find("desk")!=std::string::npos) return "table";
    if (k.find("robot")!=std::string::npos) return "robot";
    if (k.find("bin")!=std::string::npos || k.find("tray")!=std::string::npos) return "bin";
    if (k.find("conveyor")!=std::string::npos) return "conveyor";
    if (k.find("pallet")!=std::string::npos) return "pallet";
    if (k.find("box")!=std::string::npos || k.find("carton")!=std::string::npos) return "box";
    if (k.find("shelf")!=std::string::npos || k.find("rack")!=std::string::npos) return "shelf";
    if (k.find("wall")!=std::string::npos || k.find("pillar")!=std::string::npos) return "wall";
    return "other";
  }

  void onDisplay(const moveit_msgs::msg::DisplayTrajectory::SharedPtr msg){
    if (!psm_ || !psm_->getPlanningScene()) return;
    // 为评估机器人与环境距离创建规划场景快照。
    auto scene = psm_->getPlanningScene();
    double min_d = std::numeric_limits<double>::infinity();
    size_t total_pts = 0, coll_pts = 0;

    planning_scene::PlanningScenePtr snapshot;
    {
      planning_scene_monitor::LockedPlanningSceneRO ls(psm_);
      snapshot = ls->diff();
    }

    struct ObjInfo { std::string id; std::string type_key; Eigen::Vector3d pos; };
    std::vector<ObjInfo> objs;
    // 收集世界对象并标记最近的障碍类别。
    for (const auto& obj_id : snapshot->getWorld()->getObjectIds()) {
      auto co = snapshot->getWorld()->getObject(obj_id);
      if (!co) continue;
      ObjInfo oi; oi.id = co->id_;
      oi.type_key = co->type_.key;
      if (!co->shape_poses_.empty()) {
        oi.pos = co->shape_poses_.front().translation();
        objs.push_back(oi);
      }
    }

    std::string nearest_id = "unknown", nearest_class="other"; double nearest_d = std::numeric_limits<double>::quiet_NaN();

    for (const auto& traj : msg->trajectory) {
      const auto& names = traj.joint_trajectory.joint_names;
      for (const auto& pt : traj.joint_trajectory.points) {
        total_pts++;
        // 根据轨迹点重建机器人状态以计算安全间隙。
        moveit::core::RobotState state(snapshot->getRobotModel());
        state.setToDefaultValues();
        for (size_t i=0; i<names.size() && i<pt.positions.size(); ++i) {
          state.setVariablePosition(names[i], pt.positions[i]);
        }
        state.update();

        collision_detection::DistanceRequest dreq;
        dreq.enable_signed_distance = true;
        collision_detection::DistanceResult dres;
        double dist = snapshot->distanceToCollision(state, dreq, dres);
        if (dist < min_d) min_d = dist;

        const moveit::core::LinkModel* tool = nullptr;
        for (auto* lm : snapshot->getRobotModel()->getLinkModels()){
          if (lm->getName().find("tool0")!=std::string::npos){ tool=lm; break; }
        }
        if (!tool) {
          auto names = snapshot->getRobotModel()->getLinkModelNames();
          if (!names.empty()) tool = snapshot->getRobotModel()->getLinkModel(names.back());
        }
        if (tool){
          Eigen::Isometry3d T = state.getGlobalLinkTransform(tool);
          Eigen::Vector3d p = T.translation();
          for (const auto& oi : objs){
            double d = (oi.pos - p).norm();
            if (!std::isfinite(nearest_d) || d < nearest_d){
              nearest_d = d;
              nearest_id = oi.id;
              nearest_class = mapClass(oi.type_key);
            }
          }
        }

        collision_detection::CollisionRequest creq; collision_detection::CollisionResult cres;
        snapshot->checkCollision(creq, cres, state);
        if (cres.collision) coll_pts++;
      }
    }
    std_msgs::msg::Float64 m; m.data = std::isfinite(min_d) ? min_d : -1.0; pub_min_->publish(m);
    std_msgs::msg::Float64 r; r.data = (total_pts>0) ? (static_cast<double>(coll_pts)/static_cast<double>(total_pts)) : 0.0; pub_ratio_->publish(r);
    std_msgs::msg::Float64 dn; dn.data = std::isfinite(nearest_d)? nearest_d : std::numeric_limits<double>::quiet_NaN(); pub_near_d_->publish(dn);
    std_msgs::msg::String sid; sid.data = nearest_id; pub_near_id_->publish(sid);
    std_msgs::msg::String scls; scls.data = nearest_class; pub_near_cls_->publish(scls);
  }

  std::string display_topic_, publish_ns_, mapping_yaml_;
  rclcpp::Subscription<moveit_msgs::msg::DisplayTrajectory>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_min_, pub_ratio_, pub_near_d_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_near_id_, pub_near_cls_;
  planning_scene_monitor::PlanningSceneMonitorPtr psm_;
  std::unordered_map<std::string,std::string> class_map_;
};

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WorldDistanceNode>());
  rclcpp::shutdown();
  return 0;
}
