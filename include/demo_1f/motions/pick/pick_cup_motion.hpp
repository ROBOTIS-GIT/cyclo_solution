#pragma once
#include "demo_1f/motions/common/cup_motion.hpp"
#include "demo_1f/motions/common/head_cup_observer.hpp"
#include "demo_1f/motions/pick/pick_geometry.hpp"

namespace demo_1f {
// What the last successful pick did; PlaceCupMotion puts the cup back by reversing it.
struct PickRecord {
  std::string arm;
  geometry_msgs::msg::Pose pregrasp, grasp; // Measured TCP before the insert and when closed.
  std::vector<double> lifted_joints;         // Arm joints after the lift, in config order.
};

// Side grasp from the initial pose only: open -> observe (image after the start) -> PTP pregrasp
// (or clear + lower) -> insert -> close -> attach -> lift. Refused elsewhere before opening.
// Observe: one fresh frame within 5 mm of the saved cup, else the 3-sample track.
// Empty grasp: open -> back out -> initial pose -> again; 3 regrasps, then CUP_GRASP_EMPTY.
// continuous_insert: initial -> pregrasp -> insert as one smoothed joint path; the separate
// steps when rejected before motion.
// continue_into (demo): receiver contact scene, then lift + handover steps as one path;
// rejected before motion -> contact revoked and the plain lift.
// Preview never moves.
class PickCupMotion final : public CupMotion {
public:
  PickCupMotion(const Config & robot,
      const ApproachConfig & config,
      const PickCupConfig & pick,
      RobotContext & context,
      ExecutorPort & executor,
      ApproachScenePort & scene);

  void tick() override;
  // Demo only, after start(): the lift leaves 2 cm up without stopping into these steps.
  bool continue_into(std::vector<Step> handover_steps, std::string receiver) override;
  bool continued_into_handover() const override { return continued_; }

  const std::optional<PickRecord> & last_pick() const {
    return last_pick_;
  }

private:
  const char * initial_phase() const override {
    return "PICK_APPROACH";
  }

  void reset() override;
  Step pose_step(const std::string & name, const geometry_msgs::msg::Pose & pose) const;
  Step linear_step(const std::string & name, const geometry_msgs::msg::Pose & pose) const;
  bool move(const std::string & phase, const geometry_msgs::msg::Pose & pose);
  bool linear(const std::string & phase, const geometry_msgs::msg::Pose & pose);
  void prepare_continuous();
  void start_continuous();
  void step_by_step(const std::string & why); // Fallback before motion; why joins the failure.
  void begin_attempt(); // Waits briefly for the initial pose, then opens; refuses elsewhere.
  void observe();       // Preview: the saved cup. Execution: only an image after the start.
  void watch_frame();   // Keeps the newest fresh frame near the saved cup.
  void log_observation(const char * how) const;
  void approach_cup();
  bool open_gripper();
  bool close_gripper();
  bool grip_held();       // After PICK_CLOSE: above 0.40 rad or unknown is empty.
  void recover();         // Empty: open -> back out the insert line -> initial pose.
  void recover_home();
  void after_recovery(); // Grasp again, or CUP_GRASP_EMPTY after max_regrasps.
  bool apply_scene(const std::string & name = "PICK_SCENE");
  bool allow_contact(const std::string & name = "PICK_CONTACT_SCENE");
  bool attach_cup();
  void prepare_insert();
  std::optional<Step> lift_step(); // Joint-line lift from the measured TCP; nullopt: failed.
  void lift();
  void lift_by_line(const std::string & why); // LIN lift after the joint line was rejected.
  void lift_into_handover();                  // Lift + handover steps as one path.
  void no_blend(const std::string & why);     // Contact revoked, then lift().
  void finish_blend();
  void clear_above();
  bool capture_arm_joints(bool both_arms = false);
  bool arm_unmoved() const;
  std::vector<std::string> finger_links(bool with_base) const;
  HeadCupObserver observer_;
  const PickCupConfig & pick_;
  void finish_approach();
  geometry_msgs::msg::Pose pregrasp_, body_, insert_;
  std::map<std::string, double> start_joints_; // Arm joints before a move with a fallback.
  TimePoint attempt_started_; // The arm was at the initial pose: older cup images are refused.
  std::optional<geometry_msgs::msg::Point> saved_cup_; // Cup known before this attempt.
  std::optional<geometry_msgs::msg::PoseStamped> near_frame_; // Fresh frame near saved_cup_.
  std::string direct_failure_;                  // Kept for the fallback failure message.
  geometry_msgs::msg::Pose grasp_tcp_;          // Measured TCP when the lift starts.
  geometry_msgs::msg::Pose lift_target_;        // Lift end; the LIN fallback reuses it.
  bool lift_line_{false};                       // Lift running as a checked joint line.
  std::vector<Step> handover_steps_;            // continue_into(); empty: plain lift.
  std::string handover_receiver_;
  bool continued_{false};                       // The last pick ran the handover steps.
  int grasps_{0};                               // Grasps closed in this run.
  std::string empty_grasp_;                     // Last empty-grasp reason (failure detail).
  std::optional<PickRecord> last_pick_;
  // Lifted joints: given (planned lift end) or measured now.
  void record_pick(const std::optional<std::vector<double>> & lifted = std::nullopt);
};
} // namespace demo_1f
