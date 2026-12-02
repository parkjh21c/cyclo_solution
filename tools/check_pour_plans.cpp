#include "demo_1f/motions/common/cup_config.hpp"
#include "demo_1f/motions/pour/cup_pour_motion.hpp"
#include "demo_1f/runtime/config.hpp"
#include "demo_1f/runtime/execution/round_trip_path.hpp"
#include "demo_1f/runtime/execution/trajectory_smoother.hpp"
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <thread>
#include <utility>

namespace {
using namespace std::chrono_literals;
using Move = moveit_msgs::action::MoveGroup;
using Codes = moveit_msgs::msg::MoveItErrorCodes;
using demo_1f::Config;

std::string error_name(int code) {
  switch (code) {
    case Codes::SUCCESS: return "SUCCESS";
    case Codes::FAILURE: return "FAILURE";
    case Codes::NO_IK_SOLUTION: return "NO_IK_SOLUTION";
    case Codes::PLANNING_FAILED: return "PLANNING_FAILED";
    case Codes::INVALID_MOTION_PLAN: return "INVALID_MOTION_PLAN";
    case Codes::TIMED_OUT: return "TIMED_OUT";
    case Codes::START_STATE_IN_COLLISION: return "START_STATE_IN_COLLISION";
    case Codes::GOAL_IN_COLLISION: return "GOAL_IN_COLLISION";
    default: return "MoveIt error " + std::to_string(code);
  }
}

template<class Future>
void wait(const rclcpp::Node::SharedPtr & node, Future & future, double seconds) {
  if (rclcpp::spin_until_future_complete(node, future,
          std::chrono::duration<double>(seconds)) != rclcpp::FutureReturnCode::SUCCESS) {
    throw std::runtime_error("Read/planning request timed out or was interrupted");
  }
}

geometry_msgs::msg::Pose pose_message(const Eigen::Isometry3d & transform) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  const Eigen::Quaterniond q(transform.rotation());
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

// Match the ordinary pose/LIN branch of runtime/execution/moveit_goal.cpp.
Move::Goal planning_goal(const Config & config, const moveit_msgs::msg::PlanningScene & scene,
    const moveit_msgs::msg::RobotState & start, const geometry_msgs::msg::Pose & pose,
    const std::string & planner, double speed, double acceleration) {
  Move::Goal goal;
  auto & request = goal.request;
  const auto & arm = config.arms.at("right");
  request.group_name = arm.group;
  request.pipeline_id = config.pipeline;
  request.planner_id = planner;
  request.num_planning_attempts = config.pipeline == "ompl" ? config.ompl_planning_attempts : 1;
  request.allowed_planning_time = config.planning_time;
  request.max_velocity_scaling_factor = speed;
  request.max_acceleration_scaling_factor = acceleration;
  request.start_state = start;
  request.start_state.is_diff = false;
  moveit_msgs::msg::Constraints constraints;
  moveit_msgs::msg::PositionConstraint position;
  position.header.frame_id = config.planning_frame;
  position.link_name = arm.tcp;
  position.weight = 1;
  shape_msgs::msg::SolidPrimitive region;
  region.type = region.SPHERE;
  region.dimensions = {config.pose_position_tolerance};
  position.constraint_region.primitives.push_back(region);
  position.constraint_region.primitive_poses.push_back(pose);
  constraints.position_constraints.push_back(position);
  moveit_msgs::msg::OrientationConstraint orientation;
  orientation.header.frame_id = config.planning_frame;
  orientation.link_name = arm.tcp;
  orientation.orientation = pose.orientation;
  orientation.absolute_x_axis_tolerance = config.pose_orientation_tolerance;
  orientation.absolute_y_axis_tolerance = config.pose_orientation_tolerance;
  orientation.absolute_z_axis_tolerance = config.pose_orientation_tolerance;
  orientation.weight = 1;
  constraints.orientation_constraints.push_back(orientation);
  request.goal_constraints.push_back(constraints);
  goal.planning_options.plan_only = true;
  goal.planning_options.replan = false;
  goal.planning_options.look_around = false;
  // A complete private scene snapshot prevents mixing live and hypothetical joint states.
  goal.planning_options.planning_scene_diff = scene;
  goal.planning_options.planning_scene_diff.is_diff = false;
  goal.planning_options.planning_scene_diff.robot_state = start;
  goal.planning_options.planning_scene_diff.robot_state.is_diff = false;
  return goal;
}

// Sends one plan-only goal; on success the state moves to the planned end.
bool send(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    moveit::core::RobotState & state, const Move::Goal & goal, const std::string & label,
    moveit_msgs::msg::RobotTrajectory * trajectory = nullptr) {
  auto accepted = client->async_send_goal(goal);
  wait(node, accepted, 10);
  const auto handle = accepted.get();
  if (!handle) throw std::runtime_error(label + ": planning goal rejected");
  auto pending = client->async_get_result(handle);
  try {
    wait(node, pending, std::max(60., config.planning_time + 10));
  } catch (...) {
    auto cancellation = client->async_cancel_goal(handle);
    try { wait(node, cancellation, 5); } catch (...) {}
    throw;
  }
  const auto response = pending.get();
  if (!response.result) throw std::runtime_error(label + ": missing planning result");
  const auto & result = *response.result;
  std::cout << label << " code=" << result.error_code.val
            << " name=" << error_name(result.error_code.val)
            << " action_status=" << static_cast<int>(response.code)
            << " planning_seconds=" << result.planning_time
            << " source=" << std::quoted(result.error_code.source)
            << " reason=" << std::quoted(result.error_code.message.empty()
                ? (result.error_code.val == Codes::SUCCESS ? "success" :
                    "MoveIt supplied no reason; inspect move_group logs for this request")
                : result.error_code.message) << std::endl;
  if (!result.executed_trajectory.joint_trajectory.points.empty() ||
      !result.executed_trajectory.multi_dof_joint_trajectory.points.empty()) {
    throw std::runtime_error("Server reported execution for a plan-only request; aborting checks");
  }
  if (response.code != rclcpp_action::ResultCode::SUCCEEDED ||
      result.error_code.val != Codes::SUCCESS) return false;
  demo_1f::validate_round_trip_path(result.planned_trajectory, config.arms.at("right").joints);
  const auto & path = result.planned_trajectory.joint_trajectory;
  for (size_t i = 0; i < path.joint_names.size(); ++i) {
    if (std::abs(path.points.front().positions[i] - state.getVariablePosition(path.joint_names[i])) >
        config.continuous_start_tolerance) {
      throw std::runtime_error(label + ": planner changed the requested starting state");
    }
  }
  state.setVariablePositions(path.joint_names, path.points.back().positions);
  state.zeroVelocities();
  state.zeroAccelerations();
  state.update();
  if (trajectory) *trajectory = result.planned_trajectory;
  return true;
}

bool plan(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const moveit_msgs::msg::PlanningScene & scene, moveit::core::RobotState & state,
    const geometry_msgs::msg::Pose & target, const std::string & label,
    const std::string & planner, double speed, double acceleration,
    moveit_msgs::msg::RobotTrajectory * trajectory = nullptr) {
  moveit_msgs::msg::RobotState start;
  moveit::core::robotStateToRobotStateMsg(state, start);
  const auto goal = planning_goal(config, scene, start, target, planner, speed, acceleration);
  std::cout << label << " request=" << goal.request.pipeline_id << '/' << planner
            << " plan_only=true speed=" << speed << " acceleration=" << acceleration
            << " planning_time=" << config.planning_time
            << " position_tolerance=" << config.pose_position_tolerance
            << " orientation_tolerance=" << config.pose_orientation_tolerance << '\n';
  std::cout << label << " target=" << target.position.x << ',' << target.position.y << ','
            << target.position.z << ',' << target.orientation.x << ',' << target.orientation.y << ','
            << target.orientation.z << ',' << target.orientation.w << '\n';
  return send(node, client, config, state, goal, label, trajectory);
}

// Joint PTP like the pour_return step (planning_tolerance 0.0005 rad).
bool plan_joints(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const moveit_msgs::msg::PlanningScene & scene, moveit::core::RobotState & state,
    const std::vector<double> & target, const std::string & label, demo_1f::MotionScale scale) {
  moveit_msgs::msg::RobotState start;
  moveit::core::robotStateToRobotStateMsg(state, start);
  geometry_msgs::msg::Pose unused;
  unused.orientation.w = 1;
  auto goal = planning_goal(config, scene, start, unused, "PTP", scale.velocity, scale.acceleration);
  auto & constraints = goal.request.goal_constraints.front();
  constraints.position_constraints.clear();
  constraints.orientation_constraints.clear();
  const auto & joints = config.arms.at("right").joints;
  std::cout << label << " request=" << goal.request.pipeline_id << "/PTP plan_only=true speed="
            << scale.velocity << " target=";
  for (size_t i = 0; i < joints.size(); ++i) {
    moveit_msgs::msg::JointConstraint joint;
    joint.joint_name = joints[i];
    joint.position = target.at(i);
    joint.tolerance_above = joint.tolerance_below = .0005;
    joint.weight = 1;
    constraints.joint_constraints.push_back(joint);
    std::cout << (i ? "," : "") << target[i];
  }
  std::cout << '\n';
  return send(node, client, config, state, goal, label);
}

// Inputs to re-plan the sweep geometry for each rise height and inward move.
struct RiseGrid {
  geometry_msgs::msg::Pose tcp, basket;
  double cup_height{0};
  std::vector<double> heights, inwards, untilts;
};

// First colliding knot (scene ACM): time, segment, TCP drop below the start; lowest TCP overall.
std::string first_hit(const demo_1f::SmoothPath & path, planning_scene::PlanningScene & scene,
    moveit::core::RobotState state, const std::string & tcp) {
  const auto & trajectory = path.trajectory.joint_trajectory;
  if (trajectory.points.empty()) return "n/a";
  const auto z_at = [&](const trajectory_msgs::msg::JointTrajectoryPoint & point) {
    state.setVariablePositions(trajectory.joint_names, point.positions);
    state.update();
    return state.getGlobalLinkTransform(tcp).translation().z();
  };
  const double z0 = z_at(trajectory.points.front());
  double lowest = z0, lowest_t = 0;
  std::string hit = "none";
  for (const auto & point : trajectory.points) {
    const double z = z_at(point), t = rclcpp::Duration(point.time_from_start).seconds();
    if (z < lowest) {
      lowest = z;
      lowest_t = t;
    }
    if (hit != "none" || !scene.isStateColliding(state)) continue;
    const bool in_rise = !path.segment_end_times.empty() && t <= path.segment_end_times.front();
    std::ostringstream out;
    out << std::fixed << std::setprecision(3) << t << "s(" << (in_rise ? "rise" : "line")
        << ",dz=" << z - z0 << ')';
    hit = out.str();
  }
  std::ostringstream out;
  out << std::fixed << std::setprecision(3) << "first_hit=" << hit << " rise_end="
      << (path.segment_end_times.empty() ? 0.0 : path.segment_end_times.front())
      << "s lowest_dz=" << lowest - z0 << '@' << lowest_t << 's';
  return out.str();
}

// Robot and attached cup to basket_* objects over the sampled path; scene allowances ignored.
std::string basket_distance(const demo_1f::SmoothPath & path, planning_scene::PlanningScene & scene,
    moveit::core::RobotState state) {
  auto acm = scene.getAllowedCollisionMatrix();
  for (const auto & id : scene.getWorld()->getObjectIds()) {
    const bool basket = id.rfind("basket_", 0) == 0;
    acm.setEntry(id, !basket);
    acm.setDefaultEntry(id, !basket);
  }
  collision_detection::DistanceRequest request;
  request.acm = &acm;
  request.enable_signed_distance = true;
  request.type = collision_detection::DistanceRequestType::GLOBAL;
  const auto & trajectory = path.trajectory.joint_trajectory;
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto & row : demo_1f::sample_joint_path(trajectory, .05)) {
    state.setVariablePositions(trajectory.joint_names, row);
    state.update();
    collision_detection::DistanceResult result;
    scene.getCollisionEnv()->distanceRobot(request, result, state);
    const double distance = result.minimum_distance.distance;
    if (std::isfinite(distance) && distance < 1e6) nearest = std::min(nearest, distance);
  }
  if (!std::isfinite(nearest)) return "n/a";
  std::ostringstream out;
  out << std::fixed << std::setprecision(4) << nearest;
  return out.str();
}

// Continuous return grid: tilted rise (PTP endpoints) + one coordinated joint line home,
// smoothed and validated as the executor's mixed path (start_sequence, moveit_goal.cpp).
void check_continuous(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const demo_1f::PourConfig & pour, const moveit_msgs::msg::PlanningScene & message,
    const moveit::core::RobotModelConstPtr & model, const moveit::core::RobotState & start,
    const std::vector<double> & home, const RiseGrid & grid, size_t index, double angle) {
  const auto * group = model->getJointModelGroup(config.coordinated_group);
  if (!group) throw std::runtime_error("Missing coordinated group");
  std::vector<std::string> names; // Joint-line variables, as coordinated_variables().
  for (const auto * joint : group->getActiveJointModels()) {
    for (const auto & name : joint->getVariableNames()) names.push_back(name);
  }
  const auto & right = config.arms.at("right").joints;
  std::vector<double> left; // The left arm stays where the chain left it.
  for (const auto & name : config.arms.at("left").joints) left.push_back(start.getVariablePosition(name));
  for (const double h : grid.heights) {
    for (const double d : grid.inwards) {
      for (const double u : grid.untilts) {
      std::ostringstream tag;
      tag << std::fixed << std::setprecision(3) << " end_angle=" << static_cast<int>(angle)
          << " rise=" << h << " inward=" << d << " untilt=" << u;
      const auto report = [&](const std::string & result, const std::string & duration,
                              const std::string & distance, const std::string & why,
                              const std::string & where = "") {
        std::cout << "continuous" << tag.str() << " result=" << result << " duration=" << duration
                  << " min_distance=" << distance << (where.empty() ? "" : " " + where)
                  << " reason=" << std::quoted(why) << '\n';
      };
      auto c = pour;
      c.sweep_rise = h;
      c.sweep_rise_inward = d;
      c.sweep_rise_untilt = u;
      std::string reason;
      const auto geometry = demo_1f::plan_pour_sweep(grid.tcp, grid.basket, grid.cup_height, c, reason);
      if (!geometry || index >= geometry->rises.size()) {
        report("PLAN_FAILED", "n/a", "n/a", reason.empty() ? "no rise pose" : reason);
        continue;
      }
      const auto & target = geometry->rises[index];
      demo_1f::Step rise;
      rise.name = "pour_rise";
      rise.type = "pose";
      rise.arm = "right";
      rise.frame = config.planning_frame;
      rise.target = {target.position.x, target.position.y, target.position.z,
          target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w};
      rise.velocity_scale = pour.tilt_speed;
      rise.acceleration_scale = pour.tilt_acceleration;
      rise.timeout = 60;
      rise.endpoints_only = true;
      rise.exit_along_line = true;
      rise.tcp_line_tolerance = pour.sweep_rise_line_tolerance;
      demo_1f::Step line;
      line.name = "pour_return_line";
      line.type = "dual_joint";
      line.arm = "right";
      line.joint_line = true;
      line.joint_line_replan = false;
      line.right_target = home;
      line.left_target = left;
      line.tolerance = M_PI / 180;
      line.planning_tolerance = .0005;
      line.velocity_scale = pour.return_scale.velocity;
      line.acceleration_scale = pour.return_scale.acceleration;
      line.timeout = 60;
      const std::vector<demo_1f::Step> steps = {rise, line};
      demo_1f::MotionSequence sequence;
      sequence.steps = steps;
      reason = demo_1f::validate_motion_sequence(sequence, config);
      if (!reason.empty()) {
        report("PLAN_FAILED", "n/a", "n/a", reason);
        continue;
      }
      auto state = start;
      moveit_msgs::msg::RobotTrajectory planned;
      if (!plan(node, client, config, message, state, target, "pour_rise" + tag.str(), "PTP",
              rise.velocity_scale, rise.acceleration_scale, &planned)) {
        report("PLAN_FAILED", "n/a", "n/a", "pour_rise PTP planning failed");
        continue;
      }
      try {
        // Widen the pose segment to the coordinated variables (widen_to_coordinated).
        moveit_msgs::msg::RobotTrajectory wide;
        wide.joint_trajectory.joint_names = names;
        const auto & source = planned.joint_trajectory;
        for (const auto & point : source.points) {
          trajectory_msgs::msg::JointTrajectoryPoint row;
          row.time_from_start = point.time_from_start;
          for (const auto & name : names) {
            const auto moved = std::find(source.joint_names.begin(), source.joint_names.end(), name);
            row.positions.push_back(moved != source.joint_names.end()
                ? point.positions.at(moved - source.joint_names.begin())
                : start.getVariablePosition(name));
          }
          wide.joint_trajectory.points.push_back(std::move(row));
        }
        demo_1f::validate_held_arm_path(wide.joint_trajectory, rise, config);
        // Two-point joint line from the rise end to the targets, no planner (moveit_goal.cpp).
        moveit_msgs::msg::RobotTrajectory joint_line;
        joint_line.joint_trajectory.joint_names = names;
        trajectory_msgs::msg::JointTrajectoryPoint first, last;
        for (const auto & name : names) {
          const double value = state.getVariablePosition(name);
          double goal = value;
          const auto r = std::find(right.begin(), right.end(), name);
          const auto & left_names = config.arms.at("left").joints;
          const auto l = std::find(left_names.begin(), left_names.end(), name);
          if (r != right.end()) goal = home.at(r - right.begin());
          if (l != left_names.end()) goal = left.at(l - left_names.begin());
          first.positions.push_back(value);
          last.positions.push_back(goal);
        }
        joint_line.joint_trajectory.points = {first, last};
        planning_scene::PlanningScene scene(model);
        if (!scene.setPlanningSceneMsg(message)) throw std::runtime_error("Cannot load the planning scene");
        scene.setCurrentState(start);
        const auto path = demo_1f::smooth_segments({wide, joint_line}, steps, config, model);
        std::ostringstream duration;
        duration << std::fixed << std::setprecision(3)
                 << rclcpp::Duration(path.trajectory.joint_trajectory.points.back().time_from_start)
                        .seconds();
        // Distance also on a rejected path: it shows how deep a collision goes.
        const auto distance = basket_distance(path, scene, start);
        const auto where = first_hit(path, scene, start, config.arms.at("right").tcp);
        try {
          demo_1f::validate_smooth_path(path, steps, config, scene);
        } catch (const std::exception & error) {
          report("REJECTED", duration.str(), distance, error.what(), where);
          continue;
        }
        report("OK", duration.str(), distance, "", where);
      } catch (const std::exception & error) {
        report("REJECTED", "n/a", "n/a", error.what());
      }
      }
    }
  }
}

// Sweep mode: tilt high + lower + sweep per end angle, then the two-part lift and the return.
int check_sweep(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const demo_1f::PourConfig & pour, const moveit_msgs::msg::PlanningScene & message,
    const moveit::core::RobotModelConstPtr & model, moveit::core::RobotState state,
    const std::vector<double> & home, const demo_1f::PourSweepPlan & geometry,
    const RiseGrid & grid, std::set<int, std::greater<int>> & remaining) {
  // The upright cup stays raised above the walls; the tilt chain brings the lip down.
  if (!plan(node, client, config, message, state, geometry.above, "pour_above", "PTP",
          pour.ptp_speed, pour.ptp_acceleration)) {
    throw std::runtime_error("Approach planning failed; no valid pre-tilt start state");
  }
  for (const auto & name : model->getVariableNames()) {
    std::cout << "pre_tilt_joint " << name << '=' << state.getVariablePosition(name) << '\n';
  }
  bool success = true;
  for (size_t i = 0; i < geometry.ends.size(); ++i) {
    auto candidate = state; // Every end angle starts from the same frozen pre-tilt state.
    const auto angle = geometry.end_angles[i];
    const auto tag = " end_angle=" + std::to_string(static_cast<int>(angle));
    remaining.erase(static_cast<int>(angle));
    const auto turn = pour.sweep_tilt_speed, turn_acc = pour.sweep_tilt_acceleration;
    const auto sweep = demo_1f::pour_sweep_steps(geometry, i, pour, "right", config.planning_frame);
    const auto check_chain = [&](bool high_tilt) {
      candidate = state;
      std::vector<demo_1f::Step> steps;
      std::vector<moveit_msgs::msg::RobotTrajectory> segments;
      const auto append = [&](const demo_1f::Step & step, const geometry_msgs::msg::Pose & target) {
        moveit_msgs::msg::RobotTrajectory segment;
        if (!plan(node, client, config, message, candidate, target, step.name + tag,
                step.type == "pose" ? "PTP" : "LIN", step.velocity_scale,
                step.acceleration_scale, &segment)) return false;
        steps.push_back(step);
        segments.push_back(std::move(segment));
        return true;
      };
      demo_1f::Step tilt;
      tilt.name = "pour_tilt";
      tilt.arm = "right";
      tilt.type = high_tilt ? "pose" : "linear";
      tilt.velocity_scale = turn;
      tilt.acceleration_scale = turn_acc;
      tilt.endpoints_only = high_tilt;
      if (!append(tilt, high_tilt ? geometry.high : geometry.tilted)) return false;
      if (high_tilt) {
        auto lower = tilt;
        lower.name = "pour_lower";
        lower.type = "linear";
        lower.velocity_scale = pour.sweep_speed;
        lower.acceleration_scale = pour.sweep_acceleration;
        lower.endpoints_only = false;
        if (!append(lower, geometry.tilted)) return false;
      }
      if (!append(sweep.front(), geometry.sweep_mids[i]) ||
          !append(sweep.back(), geometry.ends[i])) return false;
      try {
        planning_scene::PlanningScene scene(model);
        if (!scene.setPlanningSceneMsg(message)) {
          throw std::runtime_error("Cannot load the planning scene");
        }
        scene.setCurrentState(state);
        const auto path = demo_1f::smooth_segments(segments, steps, config, model);
        demo_1f::validate_smooth_path(path, steps, config, scene);
        std::cout << "sweep" << tag << " smoothed_path=OK\n";
        return true;
      } catch (const std::exception & error) {
        std::cout << "sweep" << tag << " smoothed_path=REJECTED reason="
                  << std::quoted(error.what()) << '\n';
        return false;
      }
    };
    const bool chain = check_chain(true) || check_chain(false);
    if (!chain) {
      std::cout << "sweep" << tag << " result=CHAIN_FAILED\n";
      success = false;
      continue;
    }
    // Match the two-part lift and the pre-motion fallback for its first step.
    auto lifted = candidate;
    const bool mid = plan(node, client, config, message, lifted, geometry.lift_mids[i],
        "pour_lift_mid" + tag, "PTP", turn, turn_acc) ||
        plan(node, client, config, message, lifted, geometry.lift_mids[i],
            "pour_lift_mid_lin" + tag, "LIN", pour.tilt_speed, pour.tilt_acceleration);
    const bool up = mid &&
        plan(node, client, config, message, lifted, geometry.lifts[i], "pour_lift" + tag, "LIN",
            pour.tilt_speed, pour.tilt_acceleration);
    const bool back = up && plan_joints(node, client, config, message, lifted, home,
        "pour_return" + tag, pour.return_scale);
    std::cout << "sweep" << tag << " result="
              << (back ? "OK" : up ? "RETURN_FAILED" : "LIFT_FAILED") << '\n';
    success = back && success;
    // Extra grid from the chain end; it never changes the exit code.
    check_continuous(node, client, config, pour, message, model, candidate, home, grid, i, angle);
  }
  return success ? 0 : 1;
}

int run(const rclcpp::Node::SharedPtr & node, std::set<int, std::greater<int>> & remaining,
    std::string & kind) {
  const auto remote = node->declare_parameter<std::string>("config_node", "/handover_demo");
  const auto cup_id = node->declare_parameter<std::string>("attached_cup_id", "demo_place_cup");
  RiseGrid grid; // Sweep mode: continuous return grid (rise height x inward move).
  grid.heights = node->declare_parameter<std::vector<double>>("rise_heights", {.04, .06, .08});
  grid.inwards = node->declare_parameter<std::vector<double>>("rise_inwards", {0., .03, .06});
  grid.untilts = node->declare_parameter<std::vector<double>>("rise_untilts", {.5});
  auto parameters = std::make_shared<rclcpp::SyncParametersClient>(node, remote);
  if (!parameters->wait_for_service(10s)) throw std::runtime_error("Configuration node unavailable");
  const auto names = parameters->list_parameters({}, 0, 10s).names;
  const auto values = parameters->get_parameters(names, 10s);
  if (names.empty() || values.size() != names.size()) throw std::runtime_error("Incomplete parameter snapshot");
  std::map<std::string, rclcpp::Parameter> snapshot;
  for (const auto & value : values) snapshot.emplace(value.get_name(), value);
  rclcpp::NodeOptions options;
  options.use_global_arguments(false).parameter_overrides(values);
  options.start_parameter_services(false).start_parameter_event_publisher(false);
  auto settings = std::make_shared<rclcpp::Node>("pour_plan_settings", options);
  const demo_1f::SpeedConfig speeds(*settings);
  const auto config = demo_1f::load_config(*settings, speeds);
  const auto approach = demo_1f::load_approach_config(*settings, speeds);
  const auto pour = demo_1f::load_pour_config(*settings, speeds);
  for (const auto & name : settings->list_parameters({}, 0).names) {
    if (!snapshot.count(name)) throw std::runtime_error("Live configuration lacks " + name);
  }
  const auto & frame = config.planning_frame;
  if (pour.sweep_enabled) { // Sweep: check the live end angles, whatever they are.
    remaining = {static_cast<int>(pour.angle_deg)};
    for (const double a : pour.fallback_angles_deg) remaining.insert(static_cast<int>(a));
  } else if (pour.angle_deg != 130 ||
             pour.fallback_angles_deg != std::vector<double>{115, 100}) {
    throw std::runtime_error("Live pour angles differ from 130/115/100; refusing to override production settings");
  }
  geometry_msgs::msg::PoseStamped::ConstSharedPtr observed_basket;
  auto basket_subscription = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/demo/basket_pose", rclcpp::QoS(1).reliable().transient_local(),
      [&](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose) { observed_basket = pose; });
  const auto basket_deadline = std::chrono::steady_clock::now() + 5s;
  while (rclcpp::ok() && !observed_basket && std::chrono::steady_clock::now() < basket_deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(10ms);
  }
  if (!observed_basket) throw std::runtime_error("No retained /demo/basket_pose observation");
  const auto & bp = observed_basket->pose.position;
  const auto & bq = observed_basket->pose.orientation;
  const double basket_quaternion_norm = bq.x * bq.x + bq.y * bq.y + bq.z * bq.z + bq.w * bq.w;
  const double observed_yaw = std::atan2(2 * (bq.w * bq.z + bq.x * bq.y),
      1 - 2 * (bq.y * bq.y + bq.z * bq.z));
  // Plan from the live basket observation, as /pour_cup does.
  if (observed_basket->header.frame_id != frame || !std::isfinite(bp.x) || !std::isfinite(bp.y) ||
      !std::isfinite(bp.z) || !std::isfinite(observed_yaw) ||
      std::abs(basket_quaternion_norm - 1) > .01) {
    throw std::runtime_error("Basket observation is not a valid pose in the planning frame");
  }
  const auto urdf = urdf::parseURDF(snapshot.at("robot_description").as_string());
  auto semantic = std::make_shared<srdf::Model>();
  if (!urdf || !semantic->initString(*urdf, snapshot.at("robot_description_semantic").as_string())) {
    throw std::runtime_error("Invalid live robot model");
  }
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, semantic);
  if (!model->hasLinkModel(config.arms.at("right").tcp)) throw std::runtime_error("Missing right TCP model");
  if (snapshot.count("use_sim_time")) node->set_parameter(snapshot.at("use_sim_time"));
  struct Sample {
    double position;
    double velocity;
    std::chrono::steady_clock::time_point received;
  };
  std::map<std::string, Sample> feedback;
  auto subscription = node->create_subscription<sensor_msgs::msg::JointState>(
      config.joint_states_topic, rclcpp::SensorDataQoS(),
      [&](sensor_msgs::msg::JointState::ConstSharedPtr sample) {
        if (sample->name.size() != sample->position.size()) return;
        const double age = (node->now() - rclcpp::Time(sample->header.stamp,
            node->get_clock()->get_clock_type())).seconds();
        if (!std::isfinite(age) || age < -.1 || age > config.state_max_age) return;
        for (size_t i = 0; i < sample->name.size(); ++i) {
          feedback[sample->name[i]] = {sample->position[i],
              i < sample->velocity.size() ? sample->velocity[i] :
                  std::numeric_limits<double>::quiet_NaN(), std::chrono::steady_clock::now()};
        }
      });
  // Spin until every joint has a fresh sample (also after the slow scene fetch).
  const auto wait_fresh = [&]() {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    std::string missing;
    do {
      rclcpp::spin_some(node);
      missing.clear();
      for (const auto & name : model->getVariableNames()) {
        if (model->getJointOfVariable(name)->getMimic()) continue;
        const auto found = feedback.find(name);
        if (found == feedback.end() || !std::isfinite(found->second.position) ||
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                found->second.received).count() > config.state_max_age) {
          missing = name;
          break;
        }
      }
      if (missing.empty()) break;
      std::this_thread::sleep_for(10ms);
    } while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline);
    if (!missing.empty()) throw std::runtime_error("Missing fresh joint feedback: " + missing);
  };
  wait_fresh();
  auto scene_client = node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  if (!scene_client->wait_for_service(10s)) throw std::runtime_error("Planning scene unavailable");
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  request->components.components = 1023;
  auto pending = scene_client->async_send_request(request);
  wait(node, pending, 10);
  auto message = pending.get()->scene;
  if (std::none_of(message.world.collision_objects.begin(), message.world.collision_objects.end(),
          [](const auto & object) { return object.id.rfind("basket_", 0) == 0; })) {
    throw std::runtime_error("Planning scene has no basket_* collision objects");
  }
  planning_scene::PlanningScene scene(model);
  if (message.is_diff || message.robot_state.is_diff || !scene.setPlanningSceneMsg(message)) {
    throw std::runtime_error("A complete planning scene is required");
  }
  const auto & joints = message.robot_state.joint_state;
  if (joints.name.size() != joints.position.size()) throw std::runtime_error("Malformed scene joint state");
  for (const auto & name : model->getVariableNames()) {
    if (model->getJointOfVariable(name)->getMimic()) continue;
    const auto found = std::find(joints.name.begin(), joints.name.end(), name);
    if (found == joints.name.end() || !std::isfinite(joints.position[found - joints.name.begin()])) {
      throw std::runtime_error("Scene lacks a finite explicit starting joint: " + name);
    }
  }
  auto state = scene.getCurrentState();
  wait_fresh();
  for (const auto & name : model->getVariableNames()) {
    if (model->getJointOfVariable(name)->getMimic()) continue;
    const auto & sample = feedback.at(name);
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - sample.received).count() >
        config.state_max_age) throw std::runtime_error("Feedback became stale: " + name);
    bool gripper = false;
    for (const auto & entry : config.arms) gripper = gripper || name == entry.second.gripper_joint;
    if (!gripper && (!std::isfinite(sample.velocity) || std::abs(sample.velocity) > config.stopped_velocity)) {
      throw std::runtime_error("Joint is moving or has unknown velocity: " + name);
    }
    state.setVariablePosition(name, sample.position);
  }
  const auto * group = model->getJointModelGroup(config.coordinated_group);
  if (!group) throw std::runtime_error("Missing coordinated group");
  std::vector<double> active_positions;
  for (const auto * joint : group->getActiveJointModels()) {
    for (const auto & name : joint->getVariableNames()) active_positions.push_back(state.getVariablePosition(name));
  }
  state.setJointGroupActivePositions(group, active_positions);
  state.update();
  scene.setCurrentState(state);
  const auto * attached = state.getAttachedBody(cup_id);
  if (!attached || attached->getAttachedLinkName() != config.arms.at("right").tcp ||
      attached->getShapes().empty()) {
    throw std::runtime_error("Cup geometry must already be attached to the right TCP: " + cup_id);
  }
  if (!scene.knowsFrameTransform(frame)) throw std::runtime_error("Planning frame unavailable in scene");
  const auto tcp = pose_message(scene.getFrameTransform(frame).inverse() *
      state.getGlobalLinkTransform(config.arms.at("right").tcp));
  const auto & grasp = config.motion_sequences.at("cup_left_to_right_grasp");
  const auto hold = std::find_if(grasp.steps.begin(), grasp.steps.end(), [](const auto & step) {
    return step.type == "linear" && step.target.size() == 7;
  });
  if (hold == grasp.steps.end() || hold->frame != frame ||
      std::hypot(std::hypot(tcp.position.x - hold->target[0], tcp.position.y - hold->target[1]),
          tcp.position.z - hold->target[2]) > pour.hold_tolerance) {
    throw std::runtime_error("Scene is not at the transfer hold pose; cannot reproduce the pour approach");
  }
  const auto & basket = observed_basket->pose;
  std::string reason;
  if (pour.sweep_enabled) {
    kind = "sweep end_angle=";
    const auto sweep = demo_1f::plan_pour_sweep(tcp, basket, approach.cup_height, pour, reason);
    if (!sweep) throw std::runtime_error(reason);
    std::cout << std::setprecision(17) << "basket frame=" << frame << " x=" << bp.x << " y=" << bp.y
              << " z=" << bp.z << " yaw_deg=" << observed_yaw * 180 / M_PI
              << " sweep_start_angle_deg=" << pour.sweep_start_angle_deg
              << " start_shift=" << pour.sweep_start_shift << " end_shift=" << pour.sweep_end_shift
              << " sweep_clearance=" << pour.sweep_clearance
              << " config_node=" << remote << " cup=" << cup_id << '\n';
    std::cout << "start_lip=" << sweep->start_lip.x << ',' << sweep->start_lip.y << ','
              << sweep->start_lip.z << " start_clamped=" << sweep->start_clamped
              << " end_lip=" << sweep->end_lip.x << ',' << sweep->end_lip.y << ','
              << sweep->end_lip.z << " end_clamped=" << sweep->end_clamped
              << " raise=" << sweep->raise << '\n';
    for (size_t i = 0; i < sweep->end_angles.size(); ++i) {
      std::cout << "end_angle=" << sweep->end_angles[i] << " end_raise=" << sweep->end_raises[i]
                << '\n';
    }
    for (const auto & object : message.world.collision_objects) {
      std::cout << "scene_object " << std::quoted(object.id) << " frame=" << object.header.frame_id
                << " xyz=" << object.pose.position.x << ',' << object.pose.position.y << ','
                << object.pose.position.z << '\n';
    }
    for (const auto & name : model->getVariableNames()) {
      std::cout << "initial_joint " << name << '=' << state.getVariablePosition(name) << '\n';
    }
    std::vector<double> home; // pour_return target: the transfer hold joints.
    for (const auto & name : config.arms.at("right").joints) {
      home.push_back(state.getVariablePosition(name));
    }
    state.zeroVelocities();
    state.zeroAccelerations();
    auto client = rclcpp_action::create_client<Move>(node, config.move_group_action);
    if (!client->wait_for_action_server(10s)) throw std::runtime_error("MoveGroup unavailable");
    grid.tcp = tcp;
    grid.basket = basket;
    grid.cup_height = approach.cup_height;
    return check_sweep(node, client, config, pour, message, model, state, home, *sweep, grid,
        remaining);
  }
  const auto geometry = demo_1f::plan_pour(tcp, basket, approach.cup_height, pour, reason);
  if (!geometry) throw std::runtime_error(reason);
  std::cout << std::setprecision(17) << "basket frame=" << frame << " x=" << bp.x << " y=" << bp.y
            << " z=" << bp.z << " yaw_deg=" << observed_yaw * 180 / M_PI << " shift=" << pour.shift
            << " lip=" << geometry->lip.x << ',' << geometry->lip.y << ',' << geometry->lip.z
            << " clamped=" << geometry->clamped << " config_node=" << remote << " cup=" << cup_id << '\n';
  std::cout << "scene=" << std::quoted(message.name) << " world_objects=" << message.world.collision_objects.size()
            << " attachments=" << message.robot_state.attached_collision_objects.size()
            << " joint_stamp=" << joints.header.stamp.sec << '.' << joints.header.stamp.nanosec << '\n';
  for (const auto & object : message.world.collision_objects) {
    std::cout << "scene_object " << std::quoted(object.id) << " frame=" << object.header.frame_id
              << " xyz=" << object.pose.position.x << ',' << object.pose.position.y << ','
              << object.pose.position.z << '\n';
  }
  for (const auto & name : model->getVariableNames()) {
    std::cout << "initial_joint " << name << '=' << state.getVariablePosition(name) << '\n';
  }
  state.zeroVelocities();
  state.zeroAccelerations();
  auto client = rclcpp_action::create_client<Move>(node, config.move_group_action);
  if (!client->wait_for_action_server(10s)) throw std::runtime_error("MoveGroup unavailable");
  if (!plan(node, client, config, message, state, geometry->above, "pour_above", "PTP",
          pour.ptp_speed, pour.ptp_acceleration) ||
      (geometry->raise > 0 && !plan(node, client, config, message, state, geometry->lowered,
          "pour_lower", "LIN", pour.lin_speed, pour.lin_acceleration))) {
    throw std::runtime_error("Approach planning failed; no valid pre-tilt start state");
  }
  for (const auto & name : model->getVariableNames()) {
    std::cout << "pre_tilt_joint " << name << '=' << state.getVariablePosition(name) << '\n';
  }
  const std::vector<geometry_msgs::msg::Pose> targets = {
      geometry->tilted, geometry->fallbacks.at(0), geometry->fallbacks.at(1)};
  bool success = true;
  for (size_t i = 0; i < targets.size(); ++i) {
    auto candidate = state;
    const auto angle = i == 0 ? pour.angle_deg : pour.fallback_angles_deg[i - 1];
    success = plan(node, client, config, message, candidate, targets[i],
        "pour_tilt angle=" + std::to_string(angle), "LIN", pour.tilt_speed,
        pour.tilt_acceleration) && success;
    remaining.erase(static_cast<int>(angle));
  }
  return success ? 0 : 1;
}
} // namespace

int main(int argc, char ** argv) {
  demo_1f::initialize_moveit_logging();
  rclcpp::init(argc, argv);
  int status = 2;
  std::set<int, std::greater<int>> remaining = {130, 115, 100};
  std::string kind = "pour_tilt angle=";
  try {
    auto node = std::make_shared<rclcpp::Node>("check_pour_plans");
    status = run(node, remaining, kind);
  } catch (const std::exception & error) {
    std::cerr << "CHECK_INCOMPLETE: " << error.what()
              << "; any angle without a result was NOT_REQUESTED or INCOMPLETE, not an IK failure\n";
    for (const int angle : remaining) {
      std::cerr << kind << angle << " code=UNAVAILABLE status=INCOMPLETE reason="
                << std::quoted(error.what()) << '\n';
    }
  }
  rclcpp::shutdown();
  return status;
}
