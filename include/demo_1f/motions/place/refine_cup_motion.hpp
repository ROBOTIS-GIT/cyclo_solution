#pragma once
#include "demo_1f/motions/common/cup_motion.hpp"
#include "demo_1f/motions/place/cup_rim_check.hpp"

namespace demo_1f {
// Wrist RIM observation -> lowered center -> release. Preview never moves.
// refine_observe=false releases at the approach pose without observation.
// cup_check log/on first runs CHECK_CUP_RIM; on may correct horizontally or stop (CUP_MOVED).
// A first CORRECT/STOP window is re-checked by a second window before acting.
class RefineCupMotion final : public CupMotion {
public:
  using CupMotion::CupMotion;
  void tick() override;

private:
  const char * initial_phase() const override {
    return "FIND_WRIST_RIM";
  }

  bool supports_arm(const std::string & arm) const override {
    return arm == "left";
  }

  void reset() override;
  void tilt_to_observe();
  void find_wrist_target();
  void release_in_place();
  void begin_cup_check();
  void check_cup_rim();
  void correct_after_check(const RimCheck & check, const std::string & line);
  bool record_correction_start(const geometry_msgs::msg::PoseStamped & tcp);
  bool open_gripper();
  std::optional<CupState> saved_cup_; // Saved cup read at CHECK_CUP_RIM entry.
  std::vector<RimSample> rim_samples_;
  std::optional<RimCheck> first_rim_check_; // First CORRECT/STOP window awaiting its re-check.
  std::string cup_check_note_; // Release detail after a cup check; empty without one.
  std::optional<TimePoint> view_started_;
  std::optional<TimePoint> gripper_settle_started_;
  bool dispatch_refinement(const geometry_msgs::msg::Pose & pose);
  int absent_frames_{0}, planning_retries_{0}, stable_progress_{0};
  double tilt_progress_deg_{0};
  TimePoint search_started_{};
  std::map<std::string, double> correction_start_joints_;
  int64_t last_wrist_stamp_{0};
  std::optional<geometry_msgs::msg::PoseStamped> refinement_start_, tilt_origin_;
};
} // namespace demo_1f
