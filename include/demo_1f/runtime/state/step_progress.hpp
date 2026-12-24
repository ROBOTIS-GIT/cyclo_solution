#pragma once

#include "demo_1f/msg/demo_step_status.hpp"
#include <string>
#include <vector>

namespace demo_1f {
// Reporting only. Progress is local to a motion attempt and never gates execution.
class StepProgress {
public:
  using Step = msg::DemoStepStatus;
  enum class Entry { Normal, Standalone, AfterApproach, AfterInsert };

  StepProgress() = default;
  explicit StepProgress(std::string stage, Entry entry = Entry::Normal);
  void observe(const std::string & phase, const std::string & completed = {},
      bool opening_during_approach = false);
  void skip(const std::string & name);
  const std::vector<Step> & steps() const { return steps_; }

private:
  std::string stage_;
  std::vector<Step> steps_;
  bool inserted_{false};
  int index(const std::string & phase) const;
};
} // namespace demo_1f
