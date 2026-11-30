#pragma once
#include "demo_1f/motions/common/sequence_motion.hpp"

namespace demo_1f {
class HandoverMotion : public SequenceMotion {
public:
  HandoverMotion(const Config & config, RobotContext & context, ExecutorPort & executor)
      : SequenceMotion(config, context, executor) {}
  bool is_ready_to_start(const std::string & direction, std::string & reason,
      bool prepare_only = false) const;
  bool start(const std::string & direction, std::string & reason, bool prepare_only = false);
  // The full sequence's first bundle, for a later start(direction) from this start pose.
  bool prepare(const std::string & direction, const std::map<std::string, double> & start);
};
} // namespace demo_1f
