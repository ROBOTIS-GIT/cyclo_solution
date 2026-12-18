#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace demo_1f {
// One wrist_left_check frame: FOUND flag and found rim center minus saved cup center (m).
struct RimSample {
  bool found{false};
  double dx{0}, dy{0};
  bool absent{false}; // ABSENT frame: the table is seen where the rim should be.
};

enum class RimVerdict { Release, Correct, Stop, Unclear };

struct RimCheck {
  RimVerdict verdict{RimVerdict::Stop};
  double dx{0}, dy{0}, distance{0}; // Offset after the baseline, meters.
  int found{0}, absent{0}, frames{0};
  std::string detail; // Short log text in mm.
};

inline const char * rim_verdict_name(RimVerdict verdict) {
  return verdict == RimVerdict::Release ? "RELEASE" :
         verdict == RimVerdict::Correct ? "CORRECT" :
         verdict == RimVerdict::Unclear ? "UNCLEAR" : "STOP";
}

// Median of a non-empty list; an even count takes the mean of the two middle values.
inline double rim_median(std::vector<double> values) {
  std::sort(values.begin(), values.end());
  const size_t middle = values.size() / 2;
  return values.size() % 2 ? values[middle] : (values[middle - 1] + values[middle]) / 2;
}

// Offset = per-axis median of FOUND frames minus the baseline; <= release_max releases,
// <= correct_max corrects, otherwise stops. Fewer than min_found FOUND frames: stop when
// at least min_absent frames are ABSENT, otherwise UNCLEAR (rim occluded, not missing).
inline RimCheck judge_cup_rim(const std::vector<RimSample> & samples, double baseline_x,
    double baseline_y, double release_max, double correct_max, int min_found, int min_absent) {
  RimCheck check;
  check.frames = static_cast<int>(samples.size());
  std::vector<double> xs, ys;
  for (const auto & sample : samples) {
    if (!sample.found) check.absent += sample.absent ? 1 : 0;
    if (!sample.found || !std::isfinite(sample.dx) || !std::isfinite(sample.dy)) continue;
    xs.push_back(sample.dx);
    ys.push_back(sample.dy);
  }
  check.found = static_cast<int>(xs.size());
  char text[160];
  if (check.found == 0 || check.found < min_found) {
    const bool absent = check.absent >= min_absent;
    check.verdict = absent ? RimVerdict::Stop : RimVerdict::Unclear;
    std::snprintf(text, sizeof(text), "%s: found %d absent %d of %d",
        absent ? "STOP not found" : "UNCLEAR occluded", check.found, check.absent, check.frames);
    check.detail = text;
    return check;
  }
  check.dx = rim_median(xs) - baseline_x;
  check.dy = rim_median(ys) - baseline_y;
  check.distance = std::hypot(check.dx, check.dy);
  check.verdict = check.distance <= release_max ? RimVerdict::Release :
                  check.distance <= correct_max ? RimVerdict::Correct : RimVerdict::Stop;
  std::snprintf(text, sizeof(text), "%s%s dx=%.1f dy=%.1f mm dist=%.1f mm found %d/%d",
      rim_verdict_name(check.verdict), check.verdict == RimVerdict::Stop ? " moved too far:" : "",
      check.dx * 1000, check.dy * 1000, check.distance * 1000, check.found, check.frames);
  check.detail = text;
  return check;
}

// Re-check after a first CORRECT/STOP: a RELEASE/UNCLEAR second window releases; two
// corrections within agree (m) correct by their mean offset; anything else stops.
inline RimCheck combine_cup_rim(const RimCheck & first, const RimCheck & second, double agree) {
  RimCheck check = second;
  char text[160];
  if (second.verdict == RimVerdict::Release || second.verdict == RimVerdict::Unclear) {
    check.verdict = RimVerdict::Release;
    check.detail = "RELEASE after recheck";
    return check;
  }
  const bool corrections =
      first.verdict == RimVerdict::Correct && second.verdict == RimVerdict::Correct;
  const double apart = std::hypot(first.dx - second.dx, first.dy - second.dy);
  if (corrections && apart <= agree) {
    check.verdict = RimVerdict::Correct;
    check.dx = (first.dx + second.dx) / 2;
    check.dy = (first.dy + second.dy) / 2;
    check.distance = std::hypot(check.dx, check.dy);
    std::snprintf(text, sizeof(text), "CORRECT mean dx=%.1f dy=%.1f mm dist=%.1f mm",
        check.dx * 1000, check.dy * 1000, check.distance * 1000);
  } else {
    check.verdict = RimVerdict::Stop;
    if (corrections) {
      std::snprintf(text, sizeof(text), "STOP corrections disagree by %.1f mm", apart * 1000);
    } else {
      std::snprintf(text, sizeof(text), "STOP after recheck");
    }
  }
  check.detail = text;
  return check;
}
} // namespace demo_1f
