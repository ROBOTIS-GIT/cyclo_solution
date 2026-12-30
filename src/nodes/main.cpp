#include "demo_1f/motions/handover/cup_handover_motion.hpp"
#include "demo_1f/motions/pick/pick_cup_motion.hpp"
#include "demo_1f/motions/pour/cup_pour_motion.hpp"
#include "demo_1f/motions/common/side_return.hpp"
#include "demo_1f/motions/initial/initial_pose_motion.hpp"
#include "demo_1f/motions/place/approach_cup_motion.hpp"
#include "demo_1f/motions/place/refine_cup_motion.hpp"
#include "demo_1f/motions/place/place_cup_motion.hpp"
#include "demo_1f/runtime/config.hpp"
#include "demo_1f/runtime/execution/head_commander.hpp"
#include "demo_1f/runtime/execution/trajectory_executor.hpp"
#include "demo_1f/runtime/execution/trajectory_smoother.hpp"
#include "demo_1f/tasks/recovery/demo_recovery.hpp"
#include "demo_1f/tasks/task_manager.hpp"
#include <algorithm>
#include <csignal>
#include <stdexcept>
#include <thread>

namespace {
volatile std::sig_atomic_t stop_requested = 0;

void signal_handler(int) {
  stop_requested = 1;
}
} // namespace

int main(int argc, char ** argv) {
  demo_1f::initialize_moveit_logging();
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);
  int exit_code = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("demo_manager");
    const demo_1f::SpeedConfig speeds(*node);
    const auto config = demo_1f::load_config(*node, speeds);
    for (const auto & [name, sequence] : config.motion_sequences) {
      if (!sequence.validation_error.empty()) {
        RCLCPP_WARN(node->get_logger(),
            "%s not configured: %s",
            name.c_str(),
            sequence.validation_error.c_str());
      }
    }
    const auto approach_config = demo_1f::load_approach_config(*node, speeds);
    if (const auto error = demo_1f::handover_return_error(config, approach_config.independent_return);
        !error.empty()) {
      throw std::invalid_argument("handover_return_sequence: " + error);
    }
    if (const auto error = demo_1f::cup_back_return_error(config, approach_config.independent_return);
        !error.empty()) {
      throw std::invalid_argument("cup_back_return_sequence: " + error);
    }
    if (approach_config.independent_return) {
      const auto error = demo_1f::independent_return_error(config, approach_config);
      if (!config.smooth_motion || !error.empty()) {
        throw std::invalid_argument("demo.independent_return requires smooth_motion and "
            "right_return (+ approach.place_return_sequence) with valid right-arm joint steps: " +
            (error.empty() ? std::string("smooth_motion is off") : error));
      }
    }
    demo_1f::RobotContext robot_context(*node, config,
        {approach_config.inner_radius,
            approach_config.wall_thickness,
            approach_config.max_position_error,
            demo_1f::kCupSource});
    demo_1f::TrajectoryExecutor trajectory_executor(*node, config, robot_context);
    demo_1f::HeadCommander head_commander(*node, config, robot_context);
    demo_1f::HandoverMotion handover_motion(config, robot_context, trajectory_executor);
    demo_1f::ApproachScene approach_scene(*node);
    demo_1f::InitialPoseMotion initial_motion(
        config, robot_context, trajectory_executor, &approach_scene);
    demo_1f::ApproachCupMotion approach_motion(
        config, approach_config, robot_context, trajectory_executor, approach_scene);
    demo_1f::RefineCupMotion refine_motion(
        config, approach_config, robot_context, trajectory_executor, approach_scene);
    const auto pick_config = demo_1f::load_pick_config(*node, speeds);
    demo_1f::PickCupMotion pick_motion(
        config, approach_config, pick_config, robot_context, trajectory_executor, approach_scene);
    demo_1f::CupHandoverMotion cup_handover_motion(
        config, approach_config, robot_context, trajectory_executor, approach_scene, "left");
    demo_1f::CupHandoverMotion cup_handover_back_motion(
        config, approach_config, robot_context, trajectory_executor, approach_scene, "right");
    demo_1f::PlaceCupMotion place_motion(config, approach_config, pick_config, robot_context,
        trajectory_executor, approach_scene, pick_motion);
    const auto pour_config = demo_1f::load_pour_config(*node, speeds);
    if (const auto unused = speeds.unused(*node); !unused.empty()) {
      std::string names;
      for (const auto & name : unused) names += " " + name;
      throw std::invalid_argument("speeds.yaml entries match no step (typo?):" + names);
    }
    demo_1f::CupPourMotion cup_pour_motion(
        config, approach_config, pour_config, robot_context, trajectory_executor, approach_scene,
        node.get());
    // The same right_return runs beside APPROACH_CUP and PLACE_CUP without matching arrival times.
    demo_1f::SideReturn side_return(
        config, approach_config.other_arm_return_sequence, trajectory_executor);
    demo_1f::TaskManager task_manager(*node,
        robot_context,
        handover_motion,
        {{"/approach_cup", approach_motion},
            {"/refine_cup", refine_motion},
            {"/pick_cup", pick_motion},
            {"/handover_cup", cup_handover_motion},
            {"/pour_cup", cup_pour_motion},
            {"/handover_cup_back", cup_handover_back_motion},
            {"/place_cup", place_motion}}, &initial_motion, &head_commander,
        approach_config.other_arm_return_sequence.empty() ? nullptr : &side_return,
        &trajectory_executor);
    // TaskManager declared approach.cup_moved_recoveries; recovery needs the side port.
    if (node->get_parameter("approach.cup_moved_recoveries").as_int() > 0 &&
        !approach_config.other_arm_return_sequence.empty()) {
      if (const auto error = demo_1f::left_joint_sequence_error(config, demo_1f::kCupRecoverVia);
          !error.empty()) {
        throw std::invalid_argument("approach.cup_moved_recoveries > 0: " + error);
      }
    }
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    RCLCPP_INFO(
        node->get_logger(), "Handover demo ready for requests; startup performs no robot motion");
    auto pass_started = std::chrono::steady_clock::now();
    while (rclcpp::ok()) {
      executor.spin_some();
      if (stop_requested) {
        task_manager.request_shutdown();
        if (task_manager.can_shutdown()) {
          break;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      const auto pass_ended = std::chrono::steady_clock::now();
      robot_context.note_loop(std::chrono::duration<double>(pass_ended - pass_started).count());
      pass_started = pass_ended;
    }
    if (task_manager.demo_faulted() ||
        trajectory_executor.result().state == demo_1f::ExecutionState::StopUnconfirmed) {
      RCLCPP_ERROR(
          node->get_logger(), "Shutdown with STOP_UNCONFIRMED; inspect robot before restarting");
      if (task_manager.demo_faulted()) {
        RCLCPP_ERROR(node->get_logger(), "Latched fault: %s", task_manager.fault_cause().c_str());
      }
      exit_code = 2;
    }
    executor.remove_node(node);
  } catch (const std::exception & error) {
    std::fprintf(stderr, "demo_manager: %s\n", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
