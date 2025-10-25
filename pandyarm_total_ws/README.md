
- 工作区结构：

- 核心审计/指标：
  - `pandyarm_moveit_world_audit` v0.3.0（Python，含最近障碍物标注 + YAML 类目映射）
  - `pandyarm_world_distance_cpp` v0.3.0（C++，基于 PlanningSceneMonitor 的真实最近距离 + 最近障碍物 id/class）
  - `pandyarm_dualarm_moveit_exporter` v0.4.1（Prom 导出器，含最近障碍物原子标签）
  - `pandyarm_world_nearest_aggregator` v0.2.0（按类别聚合 top-N 指标，控标签基数）

- 规划器统计：
  - `pandyarm_planner_stats_publishers`（示例发布器）
  - `pandyarm_planner_stats_bridge`（桥接到统一 topics `moveit/metrics/planner/*`）

- 安全：
  - `pandyarm_safety_fusion`（距离 + TTC + 遮挡融合，输出风险与建议动作）
  - `pandyarm_safety_manager`（/safety 服务 + 自动触发）
  - `pandyarm_safety_actions`（controller_manager 切换 + 退避执行 + 可选 ros2_canopen SDO）

- 语义：
  - `pandyarm_world_semantics`（`class_mapping.yaml` 类目映射）

- 编排：
  - `pandyarm_super_bringup`（一键 super.launch.py，开关齐全）

- 监控：
  - `pandyarm_diagnostics/grafana/*.json`
  - `prometheus_rules/*.yml`
  - `alertmanager/alertmanager.yml`

## 快速使用
```bash
colcon build --symlink-install
source install/setup.bash

ros2 launch pandyarm_super_bringup super.launch.py   include_world_labeling:=true   include_world_distance_cpp:=true   include_world_aggregator:=true   include_planner_stats_bridge:=true   include_safety_fusion:=true   include_safety_manager:=true   include_safety_actions:=true
```
> 如需让 C++ 端与 Python 端类目一致：给 `pandyarm_world_distance_cpp` 传 `class_mapping_yaml` 参数，指向 `pandyarm_world_semantics/config/class_mapping.yaml`。

```bash
ros2 launch pandyarm_world_distance_cpp world_distance.launch.py   class_mapping_yaml:=$(ros2 pkg prefix pandyarm_world_semantics)/share/pandyarm_world_semantics/config/class_mapping.yaml
```
