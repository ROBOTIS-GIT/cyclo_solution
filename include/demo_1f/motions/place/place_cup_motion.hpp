#pragma once
#include "demo_1f/motions/common/cup_motion.hpp"
#include "demo_1f/motions/pick/pick_cup_motion.hpp"
#include <optional>

namespace demo_1f {
// Loop drift: the cup sits a little differently in the hand after HANDOVER_CUP_BACK.
// Shift (dx, dy) from this pick's grasp to the run's reference; past max_shift the cup was
// moved by hand, so this grasp becomes the reference and nothing shifts.
struct PlaceAim {
  double dx{0}, dy{0};
  bool new_reference{false};
};
PlaceAim place_aim(const geometry_msgs::msg::Point & grasp,
    const std::optional<geometry_msgs::msg::Point> & reference,
    double max_shift);

// Puts the held cup back where the last pick took it, by reversing that pick:
// PTP to the recorded lifted joints -> LIN down to the grasp + place_clearance -> open ->
// detach the cup model into the world -> LIN back to the recorded pregrasp. Preview never moves.
// Grasp and pregrasp shift in x/y to the reference: the first grasp since the last new
// /run_demo (place_aim); a standalone menu 0 uses it too.
class PlaceCupMotion final : public CupMotion {
public:
  PlaceCupMotion(const Config & robot,
      const ApproachConfig & config,
      const PickCupConfig & pick,
      RobotContext & context,
      ExecutorPort & executor,
      ApproachScenePort & scene,
      const PickCupMotion & picker);
  bool is_ready_to_start(const std::string & arm,
      const std::string & cup_id,
      std::string & reason,
      bool execute = true) const override;
  bool start(const std::string & arm,
      const std::string & cup_id,
      std::string & reason,
      bool execute = true) override;
  void tick() override;
  void begin_demo_run() override {
    reference_.reset();
  }

  static constexpr double kMaxReferenceShift = .03;

private:
  const char * initial_phase() const override {
    return "PLACE_CARRY";
  }

  void reset() override;
  bool carry();
  bool linear(const std::string & phase, const geometry_msgs::msg::Pose & pose);
  bool open_gripper();
  bool detach();
  bool clear_contacts(); // After PLACE_RETREAT: hand-cup pairs checked again.
  void complete();
  void aim_at_reference(bool execute);
  const PickCupConfig & pick_;
  const PickCupMotion & picker_;
  PickRecord record_;
  geometry_msgs::msg::Pose release_; // Recorded grasp TCP raised by place_clearance.
  std::optional<geometry_msgs::msg::Point> reference_; // First grasp of this demo run.
  bool started_{false};
};
} // namespace demo_1f
