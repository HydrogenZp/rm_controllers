#pragma once

#include <onnxruntime_cxx_api.h>

#include <array>
#include <string>

namespace rm_chassis_controllers
{
class OnnxPolicy
{
public:
  static constexpr int kObservationSize = 35;
  static constexpr int kActionSize = 6;

  using Action = std::array<float, kActionSize>;
  using Observation = std::array<float, kObservationSize>;

  OnnxPolicy(const std::string& path, bool jump = false);

  std::string field(const char* key) const;
  bool hasField(const char* key) const;
  double number(const char* key) const;
  Action run(Observation& input);

private:
  Ort::Env environment_{ ORT_LOGGING_LEVEL_WARNING, "serial_leg_rl" };
  Ort::Session session_{ nullptr };
};
}  // namespace rm_chassis_controllers
