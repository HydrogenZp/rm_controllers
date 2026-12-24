#include "policy.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace rm_chassis_controllers
{
OnnxPolicy::OnnxPolicy(const std::string& path, bool jump)
{
  Ort::SessionOptions options;
  options.SetIntraOpNumThreads(1);
  options.SetInterOpNumThreads(1);
  session_ = Ort::Session(environment_, path.c_str(), options);
  Ort::AllocatorWithDefaultOptions allocator;
  const auto id = session_.GetModelMetadata().LookupCustomMetadataMapAllocated("serial_leg_interface_id", allocator);
  const char* expected = jump ? "series4_jump_in_place_v1" : "series_legged_single_100hz_v1";
  if (!id || std::string(id.get()) != expected || session_.GetInputCount() != 1 || session_.GetOutputCount() != 1)
    throw std::runtime_error("Incompatible policy metadata");

  const auto check_tensor = [](const Ort::TypeInfo& type, const Ort::AllocatedStringPtr& name,
                               const char* expected_name, int size) {
    const auto tensor = type.GetTensorTypeAndShapeInfo();
    if (std::string(name.get()) != expected_name || tensor.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        tensor.GetShape() != std::vector<int64_t>{ 1, size })
      throw std::runtime_error("Incompatible policy tensor");
  };
  check_tensor(session_.GetInputTypeInfo(0), session_.GetInputNameAllocated(0, allocator), "obs", kObservationSize);
  check_tensor(session_.GetOutputTypeInfo(0), session_.GetOutputNameAllocated(0, allocator), "actions", kActionSize);

  Observation zero{};
  run(zero);
}

std::string OnnxPolicy::field(const char* key) const
{
  Ort::AllocatorWithDefaultOptions allocator;
  const auto value = session_.GetModelMetadata().LookupCustomMetadataMapAllocated(key, allocator);
  if (!value || !*value)
    throw std::runtime_error(std::string("Missing policy field ") + key);
  return value.get();
}

bool OnnxPolicy::hasField(const char* key) const
{
  Ort::AllocatorWithDefaultOptions allocator;
  return static_cast<bool>(session_.GetModelMetadata().LookupCustomMetadataMapAllocated(key, allocator));
}

double OnnxPolicy::number(const char* key) const
{
  const auto value = field(key);
  std::size_t end = 0;
  const double result = std::stod(value, &end);
  if (end != value.size() || !std::isfinite(result))
    throw std::runtime_error(std::string("Invalid policy field ") + key);
  return result;
}

OnnxPolicy::Action OnnxPolicy::run(Observation& input)
{
  const std::array<int64_t, 2> input_shape{ { 1, kObservationSize } };
  const std::array<int64_t, 2> output_shape{ { 1, kActionSize } };
  const char* input_name = "obs";
  const char* output_name = "actions";
  Action result{};
  auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  auto source = Ort::Value::CreateTensor<float>(memory, input.data(), kObservationSize, input_shape.data(), 2);
  auto destination = Ort::Value::CreateTensor<float>(memory, result.data(), kActionSize, output_shape.data(), 2);
  session_.Run(Ort::RunOptions{ nullptr }, &input_name, &source, 1, &output_name, &destination, 1);
  if (!std::all_of(result.begin(), result.end(), [](float value) { return std::isfinite(value); }))
    throw std::runtime_error("Policy inference produced non-finite output");
  return result;
}
}  // namespace rm_chassis_controllers
