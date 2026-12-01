#include <cmath>
#include <csignal>
#include <future>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_set>

#include "rm_interfaces/msg/gimbal_region_cmd.hpp"

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav_executor/path_planner.hpp"
#include "minco_controller/trajectory_safety.hpp"
#include "tf2/utils.h"
#include "minimum_jerk_smoother/smoother.hpp"
#include "nav_executor/connector_executor.hpp"
#include "referee_msg/msg/referee.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav_executor/path_executor.hpp"
#include "nav_executor/route_monitor.hpp"
#include "nav_executor/path_collision.hpp"
#include "map_server/map_view.hpp"
#include "map_server/map_client.hpp"
#include "rclcpp/parameter_map.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "topology_global_planner/topology_global_planner.hpp"
#include "yaml-cpp/yaml.h"

namespace
{
volatile std::sig_atomic_t shutdown_requested = 0;

void requestShutdown(int)
{
  shutdown_requested = 1;
}
} // namespace

namespace nav_executor
{
// 代价地图生产端与客户端共用导航配置
rclcpp::NodeOptions mapClientOptions(
  const std::string & filename, 
  const std::string & producer, 
  bool use_sim_time)
{
  if (filename.empty()) {
    return rclcpp::NodeOptions();
  }

  const auto source_name = "/" + producer;
  auto parameters = rclcpp::parameters_from_map(
    rclcpp::parameter_map_from_yaml_file(filename, source_name.c_str()), source_name.c_str());
  if (parameters.empty()) {
    throw std::invalid_argument("缺少地图客户端配置：" + producer + " in " + filename);
  }
  const auto config = YAML::LoadFile(filename);
  const bool dynamic_required = config["map_server"]["ros__parameters"]["dynamic_obstacles_enabled"].as<bool>(false);
  // 点云需求跟随同一配置中的生产端模式，避免静态模式永久等待不存在的点云。
  {
    bool found = false;
    for (auto & parameter : parameters) {
      if (parameter.get_name() == "require_cloud") {
        parameter = rclcpp::Parameter("require_cloud", dynamic_required);
        found = true;
      }
    }
    if (!found) {parameters.emplace_back("require_cloud", dynamic_required);}
  }
  // 启动时的时钟覆盖配置同步应用于进程内客户端
  bool clock_found = false;
  for (auto & parameter : parameters) {
    if (parameter.get_name() == "use_sim_time") {
      parameter = rclcpp::Parameter("use_sim_time", use_sim_time);
      clock_found = true;
    }
  }
  if (!clock_found) {
    parameters.emplace_back("use_sim_time", use_sim_time);
  }
  return rclcpp::NodeOptions().parameter_overrides(parameters);
}

// 提前校验拓扑配置，避免加载失败后规划器静默禁用拓扑
void validateTopology(const std::string & filename)
{
  const auto root = YAML::LoadFile(filename);
  if (!root["regions"].IsSequence() || root["regions"].size() == 0 ||
      !root["connectors"].IsSequence() || root["connectors"].size() == 0)
  {
    throw std::invalid_argument("Topology requires nonempty regions and connectors sequences");
  }
  const auto point = [](const YAML::Node & value) {
    const double x = value["x"].as<double>();
    const double y = value["y"].as<double>();
    if (!std::isfinite(x) || !std::isfinite(y)) {
      throw std::invalid_argument("Topology coordinates must be finite");
    }
    return std::pair<double, double>{x, y};
  };
  std::unordered_set<std::string> regions;
  for (const auto & region : root["regions"]) {
    const auto id = region["id"].as<std::string>();
    if (id.empty() || !regions.insert(id).second || !region["polygon"].IsSequence() ||
        region["polygon"].size() < 3)
    {
      throw std::invalid_argument("Invalid topology region ID or polygon");
    }
    if (region["name"]) {
      region["name"].as<std::string>();
    }
    for (const auto & vertex : region["polygon"]) {
      point(vertex);
    }
  }
  std::unordered_set<std::string> connectors;
  for (const auto & connector : root["connectors"]) {
    const auto id = connector["id"].as<std::string>();
    const auto mode = connector["mode"].as<std::string>();
    const double cost = connector["cost"] ? connector["cost"].as<double>() : 1.0;
    if (id.empty() || !connectors.insert(id).second ||
        !regions.count(connector["from"].as<std::string>()) ||
        !regions.count(connector["to"].as<std::string>()) ||
        (mode != "two_way" && mode != "one_way") || !std::isfinite(cost) || cost < 0.0 ||
        point(connector["portal"]["start"]) == point(connector["portal"]["end"]))
    {
      throw std::invalid_argument("Invalid topology connector: " + id);
    }
    const auto action = connector["action"].as<std::string>();
    if (action != "down" && action != "step") {
      throw std::invalid_argument("Unsupported connector action: " + action);
    }
  }
}

class NavExecutor : public rclcpp::Node
{
public:
  NavExecutor(std::shared_ptr<map_server::MapClient> costmap,
    const std::shared_ptr<map_server::MapClient> & local_costmap)
      : Node("nav_executor"), costmap_(std::move(costmap)),
        tasks_(declare_parameter("goal_tolerance", 0.02),
          declare_parameter("retry_delay", 1.0),
          declare_parameter("route_monitor.replan_cooldown", 2.0),
          declare_parameter("max_planning_failures", 3))
  {
    declare_parameter("log_enabled", true);
    planning_timeout_ = declare_parameter("planning_timeout", 5.0);
    const double tick_frequency = declare_parameter("tick_frequency", 20.0);
    if (!std::isfinite(planning_timeout_) || planning_timeout_ <= 0.0 ||
        !std::isfinite(tick_frequency) || tick_frequency <= 0.0 || tick_frequency > 1000.0)
    {
      throw std::invalid_argument("planning_timeout > 0 and 0 < tick_frequency <= 1000 required");
    }
    global_frame_ = costmap_->getGlobalFrameID();
    
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("plan", qos);
    original_path_pub_ = create_publisher<nav_msgs::msg::Path>("plan_original", qos);
    smoothed_path_pub_ = create_publisher<nav_msgs::msg::Path>("plan_smoothed", qos);
    footprint_pub_ = create_publisher<visualization_msgs::msg::Marker>("/nav_executor/footprint", rclcpp::QoS(1).reliable());

    
    minimum_jerk_smoother::Config smoother_config;
    declare_parameter("path_smoother.enabled", true);
    smoother_config.timeout = declare_parameter("path_smoother.timeout", 0.3);
    smoother_config.control_spacing = declare_parameter("path_smoother.control_spacing", 0.4);
    smoother_config.corridor_range = declare_parameter("path_smoother.corridor_range", 1.0);
    smoother_config.max_speed = declare_parameter("path_smoother.max_speed", 1.0);
    smoother_config.max_acceleration = declare_parameter("path_smoother.max_acceleration", 1.0);
    smoother_config.collision_iterations =
      declare_parameter("path_smoother.collision_iterations", 6);
    smoother_config.topology_iterations = declare_parameter("path_smoother.topology_iterations", 3);
    smoother_ = std::make_unique<minimum_jerk_smoother::Smoother>(smoother_config);
    goal_id_pub_ = create_publisher<std_msgs::msg::UInt64>("nav_executor/goal_id", qos);
    state_pub_ = create_publisher<std_msgs::msg::String>("nav_executor/state", qos);
    segment_pub_ = create_publisher<std_msgs::msg::String>("nav_executor/segment", qos);
    RouteMonitorConfig monitor_config;
    monitor_config.enabled = declare_parameter("route_monitor.enabled", true);
    monitor_config.deviation_distance = declare_parameter("route_monitor.deviation_distance", 0.5);
    monitor_config.deviation_duration = declare_parameter("route_monitor.deviation_duration", 1.0);
    monitor_config.stall_duration = declare_parameter("route_monitor.stall_duration", 3.0);
    monitor_config.minimum_command_speed =
      declare_parameter("route_monitor.minimum_command_speed", 0.1);
    monitor_config.minimum_progress = declare_parameter("route_monitor.minimum_progress", 0.1);
    monitor_config.maximum_sample_gap = declare_parameter("route_monitor.maximum_sample_gap", 0.25);
    monitor_config.path_blocked_enabled =
      declare_parameter("route_monitor.path_blocked.enabled", true);
    monitor_config.blocked_lookahead_distance =
      declare_parameter("route_monitor.path_blocked.lookahead_distance", 5.0);
    monitor_config.blocked_safety_margin =
      declare_parameter("route_monitor.path_blocked.safety_margin", 0.05);
    monitor_config.blocked_confirmations =
      declare_parameter("route_monitor.path_blocked.confirmations", 3);
    monitor_config.blocked_maximum_sample_gap =
      declare_parameter("route_monitor.path_blocked.maximum_sample_gap", 1.0);
    monitor_ = std::make_unique<RouteMonitor>(monitor_config);
    path_clearance_ = costmap_->settings().robot_radius;
    for (const auto & vertex : costmap_->getRobotFootprint()) {
      path_clearance_ = std::max(path_clearance_, std::hypot(vertex.x, vertex.y));
    }
    path_clearance_ += monitor_config.blocked_safety_margin;
    RCLCPP_DEBUG(get_logger(),
      "Path blocked monitor: lookahead=%.2fm confirmations=%d clearance=%.2fm",
      monitor_config.blocked_lookahead_distance,
      monitor_config.blocked_confirmations,
      path_clearance_);

    declare_parameter("stopped_velocity_tolerance", 0.05);
    double body_radius =
      std::max(costmap_->settings().robot_radius, local_costmap->settings().robot_radius);
    for (const auto & client : {costmap_, local_costmap}) {
      for (const auto & vertex : client->getRobotFootprint()) {
        body_radius = std::max(body_radius, std::hypot(vertex.x, vertex.y));
      }
    }
    ConnectorConfig connector_config;
    const bool connector_enabled = declare_parameter("connector_executor.enabled", true);
    connector_config.region_half_width = declare_parameter("connector_executor.region_half_width", 0.8);
    connector_config.entry_extension = declare_parameter("connector_executor.entry_extension", 1.0);
    connector_config.exit_extension = declare_parameter("connector_executor.exit_extension", 0.3);
    connector_config.exit_hysteresis = declare_parameter("connector_executor.exit_hysteresis", 0.05);
    connector_config.exit_debounce = declare_parameter("connector_executor.exit_debounce", 0.2);
    connector_config.pose_timeout = declare_parameter("connector_executor.pose_timeout", 0.5);
    connector_pose_timeout_ = connector_config.pose_timeout;

    // 初始化，后续角度发布交给 updateConnector
    if (connector_enabled) {
      align_pub_ = this->create_publisher<rm_interfaces::msg::GimbalRegionCmd>("/serial/gimbal_region_cmd", rclcpp::QoS(10).reliable());

      connector_ = std::make_unique<ConnectorExecutor>(
          connector_config,
          global_frame_,
          costmap_->getRobotFootprint());
    }
    // 恢复已承诺的通道接近过程并保留配置中的入口和出口
    connector_entry_clearance_ = body_radius + 0.25;
    smoothing_body_radius_ = std::max(body_radius, path_clearance_);

    // 规划器区域反馈仅在规划线程中处理
    planner_node_ = std::make_shared<rclcpp::Node>("topology_planner");
    const bool use_topology = planner_node_->declare_parameter("TopoPlanner.use_topology", true);
    const auto configured_yaml =
      planner_node_->declare_parameter("TopoPlanner.topology_yaml", std::string{});
    if (use_topology && configured_yaml.empty()) {
      throw std::invalid_argument("TopoPlanner.topology_yaml is required when topology is enabled");
    }
    if (use_topology) {
      auto yaml_path = std::filesystem::path(configured_yaml);
      if (yaml_path.is_relative()) {
        yaml_path = std::filesystem::path(
                      ament_index_cpp::get_package_share_directory("topology_global_planner")) /
                    "config" / yaml_path;
      }
      yaml_path = yaml_path.lexically_normal();
      if (!std::filesystem::is_regular_file(yaml_path)) {
        throw std::invalid_argument("找不到拓扑配置文件：" + yaml_path.string() +
                                    "（配置值为'" + configured_yaml + "')");
      }
      validateTopology(yaml_path.string());
      planner_node_->set_parameter(
        rclcpp::Parameter("TopoPlanner.topology_yaml", yaml_path.string()));
      RCLCPP_INFO(get_logger(), "拓扑配置文件：%s", yaml_path.c_str());
    }
    planner_ = std::make_unique<topology_global_planner::TopologyGlobalPlanner>();
    planner_node_->declare_parameter(
      "TopoPlanner.connector_entry_clearance", connector_entry_clearance_);
    planner_node_->set_parameter(
      rclcpp::Parameter("TopoPlanner.connector_entry_clearance", connector_entry_clearance_));
    planner_->initialize(planner_node_,
      costmap_->getTfBuffer(),
      &snapshot_,
      global_frame_,
      costmap_->getBaseFrameID(), "TopoPlanner", path_clearance_);
    planner_executor_.add_node(planner_node_);
    worker_ = std::make_unique<PathPlanner>(
      [this](const PlanningRequest & request, PathPlanner::CancelChecker cancelled) {
        if (!costmap_->isCurrent()) {
          throw std::runtime_error("全局地图不可用或已过期");
        }
        geometry_msgs::msg::PoseStamped start;
        if (!costmap_->getRobotPose(start)) {
          throw std::runtime_error("无法取得机器人当前位置的坐标变换");
        }
        const auto deadline =
          TaskManager::Clock::now() + std::chrono::duration<double>(planning_timeout_);
        // 所有拓扑分段共用同一快照，实时地图继续更新
        snapshot_ = *costmap_->view();
        if (snapshot_.geometry().width < 3 || snapshot_.geometry().height < 3) {
          throw std::runtime_error("全局地图尚无可用数据");
        }
        // 保留原始快照，避免平滑时重复膨胀车体余量
        const auto smoothing_map = snapshot_;
        auto timed_cancel = [this, cancelled, deadline]() {
          return cancelled() || !rclcpp::ok() || TaskManager::Clock::now() >= deadline ||
            !costmap_->isCurrent(snapshot_);
        };
        auto path = planner_->plan(start, request.goal, request.active_connector, timed_cancel);
        if (TaskManager::Clock::now() >= deadline) {
          throw std::runtime_error("全局规划超过允许时间");
        }
        // 在同一规划线程平滑整条普通路段与通道路线
        original_planning_path_ = path.full_path;
        if (!get_parameter("path_smoother.enabled").as_bool()) {
          if (timed_cancel()) {throw std::runtime_error("本次规划使用的地图快照已过期");}
          if (!pathIsClear(path.full_path, smoothing_map, path_clearance_)) {
            throw std::runtime_error("原始路径未通过地图快照的碰撞检查");
          }
          RCLCPP_INFO(get_logger(),
            "路径平滑未启用：目标编号=%lu，路径版本=%lu，原始点数=%zu，输出点数=%zu，耗时=0毫秒",
            request.identity.goal_id, request.identity.plan_generation,
            path.full_path.poses.size(), path.full_path.poses.size());
          return path;
        }
        const auto smoothing_began = TaskManager::Clock::now();
        const auto result = smoother_->smooth(
          path,
          smoothing_map,
          smoothing_body_radius_,
          [this, &path](const auto & candidate) {
            return planner_->validateSmoothedPlan(path, candidate);
          },
          timed_cancel);
        if (!result.smoothed) {
          RCLCPP_WARN(get_logger(), "路径平滑未成功，已回退到原始路径：目标编号=%lu，路径版本=%lu，原因=%s",
            request.identity.goal_id, request.identity.plan_generation, result.reason.c_str());
        }
        if (timed_cancel()) {throw std::runtime_error("规划已取消、超时或使用的地图快照已过期");}
        if (!pathIsClear(result.plan.full_path, smoothing_map, path_clearance_)) {
          throw std::runtime_error("平滑路径或回退路径未通过地图快照的碰撞复检");
        }
        RCLCPP_INFO(get_logger(),
          "路径平滑：目标编号=%lu，路径版本=%lu，是否成功=%s，原始点数=%zu，输出点数=%zu，耗时=%.3f毫秒",
          request.identity.goal_id, request.identity.plan_generation, result.smoothed ? "是" : "否",
          path.full_path.poses.size(), result.plan.full_path.poses.size(),
          std::chrono::duration<double, std::milli>(TaskManager::Clock::now() - smoothing_began).count());
        return result.plan;
      },
      [this]() {
        if (!rclcpp::ok()) {
          return;
        }
        try {
          planner_executor_.spin_some();
          ready_ = costmap_->isCurrent();
        } catch (const std::exception & exception) {
          ready_ = false;
          RCLCPP_ERROR_THROTTLE(get_logger(),
            *get_clock(),
            2000,
            "规划器回调或地图激活失败：%s",
            exception.what());
        }
      },
      [this]() {
        return original_planning_path_;
      });

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "goal_pose", rclcpp::QoS(10), [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        geometry_msgs::msg::PoseStamped goal;

        // 验证目标是否合法
        try {
          goal = *msg;

          if (goal.header.frame_id.empty()) {
            throw std::invalid_argument("目标未指定坐标系");
          }

          const auto & p = goal.pose.position;
          const auto & q = goal.pose.orientation;

          const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));

          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
              !std::isfinite(norm) || norm < 1e-6)
          {
            throw std::invalid_argument("目标位置或朝向数据无效");
          }

          // 规范化四元数
          goal.pose.orientation.x /= norm;
          goal.pose.orientation.y /= norm;
          goal.pose.orientation.z /= norm;
          goal.pose.orientation.w /= norm;

          // 转换到全局坐标系
          if (goal.header.frame_id != global_frame_) {
            goal =
              costmap_->getTfBuffer()->transform(goal, global_frame_, tf2::durationFromSec(0.1));
          }

        } catch (const std::exception & exception) {

          // 无效目标只报错，不取消正在执行的任务
          RCLCPP_WARN(get_logger(), "目标被拒绝，原因：%s", exception.what());

          return;
        }

        // 判断目标是否发生变化
        if (emergency_latched_) {
          RCLCPP_WARN(get_logger(),
            "目标被拒绝：急停尚未解除，请先解除急停再发送目标");
          return;
        }
        if (!tasks_.setGoal(goal)) {
          // 重复目标保持当前执行路径
          return;
        }

        // 收到新目标后停止原执行器
        if (executor_) {
          executor_->stop("New goal");
        }

        // 使旧规划结果失效并开始新任务
        worker_->invalidate(tasks_.generation());
        publishTask();
      });

    cancel_srv_ = create_service<std_srvs::srv::Trigger>("nav_executor/cancel",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        tasks_.cancel();
        if (executor_) {
          executor_->stop("Task cancelled");
        }
        worker_->invalidate(tasks_.generation());
        publishTask();
        response->success = true;
        response->message = "Task cancelled";
      });
    
    replan_srv_ = create_service<std_srvs::srv::Trigger>("nav_executor/replan",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
      response->success = tasks_.replan();
      response->message = response->success ? "Replan requested" : "No active goal";
      if (response->success) {
        if (executor_) {
          executor_->stop("Replan requested");
        }
        worker_->invalidate(tasks_.generation());
        publishTask();
      }
    });
  
    emergency_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    
    emergency_srv_ = create_service<std_srvs::srv::Trigger>(
      "nav_executor/emergency_stop",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(emergency_mutex_);
        emergency_latched_ = true;
        if (executor_) {
          executor_->emergencyStop();
        }
        emergency_stop_requested_ = true;
        response->success = true;
        response->message = "Emergency stop latched; zero command published";
      },
      rclcpp::ServicesQoS(),
      emergency_group_);
    
      reset_emergency_srv_ = create_service<std_srvs::srv::Trigger>("nav_executor/reset_emergency_stop",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
          std_srvs::srv::Trigger::Response::SharedPtr response) {
          std::lock_guard<std::mutex> lock(emergency_mutex_);
          cancelForEmergency();
          if (executor_) {
            executor_->clearEmergencyStop();
          }
          emergency_latched_ = false;
          response->success = true;
          response->message = "Emergency stop cleared; task cancelled, submit a new goal";
        });

    tick_ = create_wall_timer(std::chrono::duration<double>(1.0 / tick_frequency), [this, local_costmap]() 
    {
      publishFootprint();

      const auto now = TaskManager::Clock::now();
      
      if (emergency_stop_requested_.exchange(false)) {
        cancelForEmergency();
      }
      
      geometry_msgs::msg::PoseStamped pose;
      const bool pose_available = costmap_->getRobotPose(pose);
     
      updateConnector(pose_available ? &pose : nullptr, now);
      checkPathBlocked(now, pose_available ? &pose : nullptr);
      
      if (auto result = worker_->takeResult()) {
        const bool current_result = result->identity == tasks_.identity();
        auto original_path = result->original_path;
        if (result->identity == tasks_.identity() && !result->plan.full_path.poses.empty()) {
          const auto grid = costmap_->view();
          if (!costmap_->isCurrent(*grid) || result->plan.full_path.header.frame_id != global_frame_ ||
              !pathIsClear(result->plan.full_path, *grid, path_clearance_))
          {
            result->plan.full_path.poses.clear();
            result->error = "Rejected plan: latest costmap is stale or path footprint is blocked";
          }
        }
        // 起点净空不足也可能没有实际轮廓接触；用明确错误类型和位置确认，不匹配日志字符串。
        
        if (current_result && (!result->error.empty() || result->plan.full_path.poses.empty()) &&
          get_parameter("recovery.enabled").as_bool())
        {
          try {
            const auto grid = local_costmap->view();
            geometry_msgs::msg::PoseStamped start;

            if (local_costmap->isCurrent(*grid) && local_costmap->getRobotPose(start)) {
              const auto footprint = local_costmap->footprintInBaseFrame(start.header.stamp);
              const minco_controller::TrajectorySafety safety(*grid, footprint, get_parameter("MPC.collision_margin").as_double());
              
              minco_controller::State observed;
              observed.x = start.pose.position.x;
              observed.y = start.pose.position.y;
              observed.yaw = tf2::getYaw(start.pose.orientation);
              
              const int contacts = safety.collisionCellCount(observed);
              const bool start_blocked = result->blocked_start &&
                result->blocked_start->header.frame_id == start.header.frame_id &&
                std::hypot(result->blocked_start->pose.position.x - observed.x,
                  result->blocked_start->pose.position.y - observed.y) <= grid->geometry().resolution;
              
              if (contacts >= 0 && (contacts > 0 || start_blocked)) {
                result->recovery_start = start;
                RCLCPP_WARN(get_logger(),
                  "规划起点受阻，启动 Recovery 停车确认：全局起点净空不足=%s，实际轮廓接触栅格=%d",
                  start_blocked ? "是" : "否", contacts);
              } else {
                RCLCPP_WARN(get_logger(),
                  "规划失败未触发 Recovery：实际接触=%d，起点阻塞位置匹配=%s",
                  contacts, start_blocked ? "是" : "否");
              }

            }
          } catch (const std::exception & error) {
            RCLCPP_WARN(get_logger(), "无法确认起点碰撞，保持规划失败处理：%s", error.what());
          }
        }

        if (tasks_.accept(std::move(*result), now)) {
          if (current_result && tasks_.state() == TaskState::PATH_READY) {
            original_path_pub_->publish(original_path);
            smoothed_path_pub_->publish(tasks_.plan().full_path);
          }
          if (tasks_.state() == TaskState::FAILED) {
            RCLCPP_WARN(get_logger(), "重新规划失败，原因：%s", tasks_.error().c_str());
          }
          if (executor_ && tasks_.state() == TaskState::PATH_READY) {
            dispatchPath();
          }
          publishTask();
        }
      }
      if (tasks_.state() == TaskState::WAITING_FOR_MAP && !costmap_->isCurrent()) {
        const auto view = costmap_->view();
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "等待有效地图：静态/派生层就绪=%s，当前版本=%lu，心跳版本=%lu，动态版本=%lu，"
          "点云健康=%u，等待版本配对=%s",
          view->ready() ? "是" : "否", view->version(), view->status().derived_version,
          view->status().dynamic_version, static_cast<unsigned>(view->status().health.cloud),
          costmap_->isUpdating() ? "是" : "否");
      }
      // 静态地图常早于定位就绪；尚无机器人 TF 时保留目标等待，不消耗规划重试。
      const bool planning_ready = ready_.load() && pose_available && costmap_->isCurrent();
      // 起点碰撞或脱困后原目标仍规划不通，输入就绪后进入 Escape。
      if (tasks_.state() == TaskState::RECOVERY_PENDING && planning_ready) {
        RCLCPP_WARN(get_logger(), "规划受阻，尝试 Recovery：%s", tasks_.error().c_str());
        requestRecovery(tasks_.identity());
      }

      const auto state_before_request = tasks_.state();

      if (auto request = tasks_.nextRequest(planning_ready, now, pose, connector_entry_clearance_)) {
        worker_->submit(std::move(*request));
        publishTask();
      } else if (tasks_.state() != state_before_request) {
        publishTask();
      }
      if (tasks_.state() == TaskState::WAITING_FOR_MAP && costmap_->isCurrent() && !pose_available) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "目标已保留，等待机器人定位 TF 就绪；尚未开始规划或运动");
      }
    });
    publishTask();
  }

  void initializeExecutor(const std::shared_ptr<map_server::MapClient> & local_costmap)
  {
    executor_ = std::make_unique<PathExecutor>(
      shared_from_this(),
      local_costmap,
      [this]() {
        // 控制线程直接查询当前视图，不能使用规划线程滞后一周期的缓存状态。
        return costmap_->isCurrent();
      },
      
      [this](PlanIdentity identity, const std::string & error, ExecutionFailure kind) {
        if (kind == ExecutionFailure::MPC_PREDICTION_COLLISION) {
          RCLCPP_WARN(get_logger(), "MPC 预测碰撞，触发全局重规划：%s", error.c_str());

          ReplanEvent event;
          event.identity = identity;
          event.reason = ReplanReason::MPC_PREDICTED_COLLISION;

          handleReplanEvent(event, TaskManager::Clock::now());
          return;
        }

        if (kind == ExecutionFailure::MAP_CHANGED) {
          if (tasks_.executionFailed(identity, error, TaskManager::Clock::now())) {
            worker_->invalidate(tasks_.generation());
            publishTask();
          }
          return;
        }

        if ((kind == ExecutionFailure::CONTROLLER_INFEASIBLE ||
             kind == ExecutionFailure::CONNECTOR_TRAVERSAL_INTERRUPTED) && requestRecovery(identity)) {
            return;
        }

        if (tasks_.terminalFailure(identity, error)) {
          worker_->invalidate(tasks_.generation());
          publishTask();
        }
      },
      [this](PlanIdentity identity) {
        if (tasks_.executionSucceeded(identity)) {
          monitor_->reset();
          publishTask();
        }
      },
      [this](PlanIdentity identity) {
        return tasks_.isPlanConfirmed(identity) || tasks_.recoveryConfirmed(identity);
      },
      [this](PlanIdentity identity, const geometry_msgs::msg::PoseStamped & pose) {
        const bool changed = tasks_.observeProgress(identity, pose, connector_entry_clearance_);
        if (tasks_.confirmRecoveryProgress(TaskManager::Clock::now(),
          get_parameter("recovery.cooldown").as_double(),
          get_parameter("route_monitor.minimum_progress").as_double()))
        {
          RCLCPP_INFO(get_logger(), "原目标导航已恢复持续前进，Recovery 连续尝试计数清零");
        }
        if (changed) {publishTask();}
      },
      [this](PlanIdentity identity,
        const geometry_msgs::msg::PoseStamped & pose,
        const geometry_msgs::msg::Twist & command) {
        if (!tasks_.isPlanConfirmed(identity)) {
          return;
        }
        const auto now = TaskManager::Clock::now();
        const auto event = monitor_->observe(tasks_.plan().full_path, identity, pose, command, now);
        if (event) {
          handleReplanEvent(*event, now);
        }
      },
      [this](PlanIdentity identity, bool success, const std::string & reason) {
        if (tasks_.finishRecovery(identity, success, reason, TaskManager::Clock::now()))
        {
          monitor_->reset();
          worker_->invalidate(tasks_.generation());
          if (success) {
            // 机构区域退出只影响低头指令，任务仍继续同一目标，等待新路径接管。
            RCLCPP_INFO(get_logger(), "Recovery 已停稳，保留目标编号=%lu，重新规划并继续导航",
              static_cast<unsigned long>(tasks_.identity().goal_id));
          }
          publishTask();
        }
      });
  }

  ~NavExecutor() override
  {
    tick_.reset();
    executor_.reset();
    worker_.reset();
    planner_executor_.remove_node(planner_node_);
    planner_.reset();
  }

private:
  void cancelForEmergency()
  {
    emergency_stop_requested_ = false;
    if (executor_) {
      executor_->stop("Emergency stop");
    }
    tasks_.cancel();
    worker_->invalidate(tasks_.generation());
    publishTask();
  }

  void publishFootprint()
  {
    if (!footprint_pub_) {
      return;
    }

    try {
      // 获取与 MPC 碰撞检测一致的车体轮廓
      const auto footprint = costmap_->footprintInBaseFrame();

      if (footprint.size() < 3) {
        return;
      }

      visualization_msgs::msg::Marker marker;

      // Footprint 已经转换到机器人控制基坐标系
      marker.header.frame_id = costmap_->getBaseFrameID();
      marker.header.stamp = now();

      marker.ns = "robot_footprint";
      marker.id = 0;
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      marker.action = visualization_msgs::msg::Marker::ADD;

      marker.pose.orientation.w = 1.0;

      // 轮廓线宽：2 cm
      marker.scale.x = 0.02;

      // 绿色轮廓
      marker.color.r = 0.0;
      marker.color.g = 1.0;
      marker.color.b = 0.4;
      marker.color.a = 1.0;

      // 使用 TF 更新轮廓在地图中的位置
      marker.frame_locked = true;

      // 将 Footprint 顶点加入 Marker
      marker.points = footprint;

      // LINE_STRIP 需要手动闭合多边形
      marker.points.push_back(footprint.front());

      marker.lifetime = rclcpp::Duration::from_seconds(0.25);   // 避免停止发布后保留过期轮廓

      footprint_pub_->publish(marker);
    }

    catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Footprint 可视化失败：%s", e.what());
    }
  }


  void dispatchPath()
  {
    if (!executor_ || tasks_.state() != TaskState::PATH_READY) {
      return;
    }

    monitor_->reset();

    std::vector<std::pair<double, double>> connector_ranges;

    double distance = 0.0;

    // 计算每个 connector 在完整路径中的累计弧长范围
    for (const auto & segment : tasks_.plan().segments) {
      const double start_distance = distance;

      for (size_t i = 1; i < segment.path.poses.size(); ++i) {
        const auto & a = segment.path.poses[i - 1].pose.position;
        const auto & b = segment.path.poses[i].pose.position;

        distance += std::hypot(b.x - a.x, b.y - a.y);
      }

      if (segment.type == topology_global_planner::SegmentType::CONNECTOR) {
        connector_ranges.emplace_back(start_distance - 1.0, distance + 0.1);
      }
    }

    executor_->acceptPath(
      tasks_.plan().full_path,
      tasks_.identity(),
      connector_ranges);
  }


  bool requestRecovery(PlanIdentity identity)
  {
    if (!executor_ ||
      (!tasks_.isPlanConfirmed(identity) && tasks_.state() != TaskState::RECOVERY_PENDING) ||
      !get_parameter("recovery.enabled").as_bool()) {return false;}
    if (!tasks_.beginRecovery(identity, TaskManager::Clock::now(),
      static_cast<int>(get_parameter("recovery.max_attempts").as_int())))
    {
      executor_->stop("Recovery 连续尝试次数耗尽");
      publishTask();
      return false;
    }
    worker_->invalidate(tasks_.generation());
    monitor_->reset();
    if (!executor_->startRecovery(tasks_.recoveryRoute(), identity, tasks_.recoveryAttempts() == 1)) {
      tasks_.finishRecovery(identity, false, "Recovery 无法启动或总距离耗尽",
        TaskManager::Clock::now());
      publishTask();
      return false;
    }
    RCLCPP_WARN(get_logger(), "进入 Recovery：目标=%lu，路径=%lu，本轮连续尝试=%u",
      identity.goal_id, identity.plan_generation, tasks_.recoveryAttempts());
    publishTask();
    return true;
  }

  void handleReplanEvent(const ReplanEvent & event, TaskManager::Clock::time_point now)
  {
    if ((event.reason == ReplanReason::EXECUTION_STALLED ||
      (event.reason == ReplanReason::PATH_BLOCKED &&
       event.path_distance <= get_parameter("recovery.max_distance").as_double())) &&
      requestRecovery(event.identity)) {return;}
    if (!tasks_.routeInvalid(event, now)) {
      return;
    }
    executor_->stop(TaskManager::reasonName(event.reason));
    worker_->invalidate(tasks_.generation());
    // RCLCPP_WARN(get_logger(),
    //   "触发路线重规划：原因=%s，目标编号=%lu，旧路径版本=%lu，新路径版本=%lu；"
    //   "累计重规划=%lu次，路径偏离=%.3f米，行进进度=%.3f米，持续时间=%.2f秒，连续阻塞检查次数=%u；"
    //   "已停车，等待新路径确认后继续",
    //   TaskManager::reasonName(event.reason),
    //   static_cast<unsigned long>(event.identity.goal_id),
    //   static_cast<unsigned long>(event.identity.plan_generation),
    //   static_cast<unsigned long>(tasks_.generation()),
    //   static_cast<unsigned long>(tasks_.replanCount()),
    //   event.path_distance,
    //   event.progress,
    //   event.duration,
    //   event.blocked_checks);
    publishTask();
  }

  void checkPathBlocked(
    TaskManager::Clock::time_point now, const geometry_msgs::msg::PoseStamped * pose)
  {
    if (!executor_ || tasks_.state() != TaskState::PATH_READY ||
        executor_->state() != ExecutionState::RUNNING)
    {
      monitor_->resetBlocked();
      return;
    }

    if (!pose) {
      monitor_->resetBlocked();
      return;
    }

    std::optional<ReplanEvent> event;
    try {
      const auto grid = costmap_->view();
      if (!costmap_->isCurrent(*grid)) {
        monitor_->resetBlocked();
        return;
      }
      event = monitor_->observeBlocked(tasks_.plan().full_path,
        tasks_.identity(),
        *pose,
        *grid,
        static_cast<int64_t>(grid->status().stamp_s * 1e9),
        costmap_->footprintInBaseFrame(pose->header.stamp),
        now);
    } catch (const std::exception & error) {
      executor_->stop(error.what());
      tasks_.terminalFailure(tasks_.identity(), error.what());
      publishTask();
      return;
    }
    if (event) {
      handleReplanEvent(*event, now);
    }
  }


  void updateConnector(
    const geometry_msgs::msg::PoseStamped * pose, 
    TaskManager::Clock::time_point now)
  {
    if (!connector_) {
      return;
    }
    
    if (pose == nullptr) {
      connector_->localizationLost();
      return;
    }

    float angle = 0.0;
    int state = connector_->observePose(*costmap_->getTfBuffer(), now, angle);

    if (state == -1) {
      return;
    }
    
    if (state == 1) {
      double current_time = this->now().seconds();

      // 小于0第一次进入，记录进入时间小于0第一次进入，记录进入时间
      if(connector_enter_time_ < 0.0) {
        connector_enter_time_ = current_time;
      }
      
      rm_interfaces::msg::GimbalRegionCmd msg;
      
      if (current_time < connector_enter_time_ + 0.5) {
        msg.chassis_mode = 1;
        msg.pass_special_region = 1;
        msg.pass_region_angle = 500.0;
      } else {
        msg.chassis_mode = 1;
        msg.pass_special_region = 1;
        msg.pass_region_angle = angle;
      }

      align_pub_->publish(msg);

      // RCLCPP_INFO(get_logger(), "通道对齐角度：%.2f°", angle.value());

    } else {
      connector_enter_time_ = -1.0;
      
      rm_interfaces::msg::GimbalRegionCmd msg;
      msg.chassis_mode = 2;
      msg.pass_special_region = 0;
      msg.pass_region_angle = 0.0;

      align_pub_->publish(msg);
    }
  
  }



  void publishTask()
  {
    std_msgs::msg::String task_status;
    task_status.data = TaskManager::stateName(tasks_.state());
    state_pub_->publish(task_status);
    const bool has_plan = !tasks_.plan().segments.empty();
    if (connector_ &&
        (!connector_plan_identity_ || *connector_plan_identity_ != tasks_.identity() ||
          connector_has_plan_ != has_plan))
    {
      try {
        connector_->setPlan(tasks_.plan());
        connector_plan_identity_ = tasks_.identity();
        connector_has_plan_ = has_plan;
      } catch (const std::exception & error) {
        RCLCPP_ERROR(get_logger(), "通道区域更新被拒绝，原因：%s", error.what());
        if (executor_) {
          executor_->stop(error.what());
        }
        tasks_.executionFailed(tasks_.identity(), error.what(), TaskManager::Clock::now());
        worker_->invalidate(tasks_.generation());
        connector_->setPlan({});
        connector_plan_identity_ = tasks_.identity();
        connector_has_plan_ = false;
      }
    }
    if (monitor_ && tasks_.state() != TaskState::PATH_READY) {
      monitor_->reset();
    }
    if (executor_ && executor_->state() == ExecutionState::RUNNING &&
        tasks_.state() != TaskState::PATH_READY && tasks_.state() != TaskState::SUCCEEDED)
    {
      executor_->stop(TaskManager::stateName(tasks_.state()));
    }
    auto path = tasks_.plan().full_path;
    path.header.frame_id = global_frame_;
    path.header.stamp = now();
    path_pub_->publish(path); // 发布空路径以撤销旧的持久路径

    if (path.poses.empty()) {
      original_path_pub_->publish(path);
      smoothed_path_pub_->publish(path);
    }

    std_msgs::msg::String segment_status;
    if (const auto * segment = tasks_.currentSegment()) {
      segment_status.data =
        std::to_string(tasks_.segmentIdentity().segment_index) + "/" +
        std::to_string(tasks_.plan().segments.size()) + " " +
        (segment->type == topology_global_planner::SegmentType::CONNECTOR ? "CONNECTOR "
                                                                          : "NORMAL ") +
        segment->connector_id + " " + segment->action;
    }
    segment_pub_->publish(segment_status);
    std_msgs::msg::UInt64 number;
    number.data = tasks_.identity().goal_id;
    goal_id_pub_->publish(number);

    if (get_parameter("log_enabled").as_bool()) {
      RCLCPP_INFO(get_logger(),
        "任务状态=%s，目标编号=%lu，路径版本=%lu，路线重规划次数=%lu，原因=%s，错误详情=%s",
        TaskManager::stateName(tasks_.state()),
        static_cast<unsigned long>(tasks_.identity().goal_id),
        static_cast<unsigned long>(tasks_.generation()),
        static_cast<unsigned long>(tasks_.replanCount()),
        TaskManager::reasonName(tasks_.lastReplanReason()),
        tasks_.error().c_str());
    }
  }


  std::shared_ptr<map_server::MapClient> costmap_;
  TaskManager tasks_;
  std::unique_ptr<ConnectorExecutor> connector_;
  rclcpp::Publisher<rm_interfaces::msg::GimbalRegionCmd>::SharedPtr align_pub_;
  std::optional<PlanIdentity> connector_plan_identity_;
  bool connector_has_plan_{false};

  double connector_pose_timeout_{0.5};
  double connector_enter_time_ = -1.0;      // 进入 connector 区域的时候的时间点

  std::atomic<bool> emergency_stop_requested_{false};
  std::atomic<bool> emergency_latched_{false};
  std::mutex emergency_mutex_;
  rclcpp::CallbackGroup::SharedPtr emergency_group_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr emergency_srv_, reset_emergency_srv_;
  std::string global_frame_;
  double planning_timeout_;
  double path_clearance_{0.0};
  double connector_entry_clearance_{0.0};
  std::atomic<bool> ready_{false};
  map_server::MapView snapshot_;
  rclcpp::Node::SharedPtr planner_node_;
  rclcpp::executors::SingleThreadedExecutor planner_executor_;
  std::unique_ptr<topology_global_planner::TopologyGlobalPlanner> planner_;
  std::unique_ptr<PathPlanner> worker_;
  std::unique_ptr<minimum_jerk_smoother::Smoother> smoother_;
  nav_msgs::msg::Path original_planning_path_; // 仅由规划线程访问
  double smoothing_body_radius_{0.0};
  std::unique_ptr<PathExecutor> executor_;
  std::unique_ptr<RouteMonitor> monitor_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr original_path_pub_, smoothed_path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr segment_pub_, state_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr goal_id_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr footprint_pub_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr replan_srv_;
  rclcpp::TimerBase::SharedPtr tick_;
};

} // namespace nav_executor



int main(int argc, char ** argv)
{
  // 先停止规划线程再关闭通信，避免默认信号处理提前销毁上下文
  rclcpp::init(argc, argv, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, requestShutdown);
  std::signal(SIGTERM, requestShutdown);

  int exit_code = 0;
  
  try {
    auto config = std::make_shared<rclcpp::Node>("nav_executor");
    const auto params_file = config->declare_parameter("navigation_params_file", std::string{});
    const bool use_sim_time = config->get_parameter("use_sim_time").as_bool();
    config.reset();
    
    auto global = std::make_shared<map_server::MapClient>("navigation_map_client", nav_executor::mapClientOptions(params_file, "map_client", use_sim_time));
    auto local = global;  // 所有消费者共享一个不可变地图接收器，不分别订阅不同时间的地图
    auto node = std::make_shared<nav_executor::NavExecutor>(global, local);
    
    node->initializeExecutor(local);
    // 控制计算期间独立接收里程计与快照，默认回调组串行处理任务和控制接口
    
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 4);
    executor.add_node(global);
    executor.add_node(node);
    auto spinning = std::async(std::launch::async, [&executor]() {
      executor.spin();
    });
    
    while (rclcpp::ok() && !shutdown_requested &&
           spinning.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready)
    {
    }
    
    executor.cancel();
    spinning.get();
    executor.remove_node(node);
    node.reset();           // 先停止规划再销毁订阅端栅格
    executor.remove_node(global);
  
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(rclcpp::get_logger("nav_executor"), "%s", exception.what());
    exit_code = 1;
  }

  rclcpp::shutdown();
  return exit_code;
}
