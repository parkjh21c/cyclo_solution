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
};

enum class RimVerdict { Release, Correct, Stop };

struct RimCheck {
  RimVerdict verdict{RimVerdict::Stop};
  double dx{0}, dy{0}, distance{0}; // Offset after the baseline, meters.
  int found{0}, frames{0};
  std::string detail; // Short log text in mm.
};

inline const char * rim_verdict_name(RimVerdict verdict) {
  return verdict == RimVerdict::Release ? "RELEASE" :
         verdict == RimVerdict::Correct ? "CORRECT" : "STOP";
}

// Median of a non-empty list; an even count takes the mean of the two middle values.
inline double rim_median(std::vector<double> values) {
  std::sort(values.begin(), values.end());
  const size_t middle = values.size() / 2;
  return values.size() % 2 ? values[middle] : (values[middle - 1] + values[middle]) / 2;
}

// Offset = per-axis median of FOUND frames minus the baseline; <= release_max releases,
// <= correct_max corrects, otherwise (or fewer than min_found FOUND frames) stops.
inline RimCheck judge_cup_rim(const std::vector<RimSample> & samples, double baseline_x,
    double baseline_y, double release_max, double correct_max, int min_found) {
  RimCheck check;
  check.frames = static_cast<int>(samples.size());
  std::vector<double> xs, ys;
  for (const auto & sample : samples) {
    if (!sample.found || !std::isfinite(sample.dx) || !std::isfinite(sample.dy)) continue;
    xs.push_back(sample.dx);
    ys.push_back(sample.dy);
  }
  check.found = static_cast<int>(xs.size());
  char text[160];
  if (check.found == 0 || check.found < min_found) {
    std::snprintf(text, sizeof(text), "STOP not found: %d/%d FOUND", check.found, check.frames);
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
} // namespace demo_1f
