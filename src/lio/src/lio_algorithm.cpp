#include "lio/lio_algorithm.hpp"

namespace lio
{

const char * ToString(const ProcessStatus status)
{
  switch (status) {
    case ProcessStatus::kSuccess:
      return "success";
    case ProcessStatus::kNotImplemented:
      return "not_implemented";
    case ProcessStatus::kInvalidInput:
      return "invalid_input";
    case ProcessStatus::kFailure:
      return "failure";
  }
  return "unknown";
}

std::string InterfaceOnlyLioAlgorithm::Name() const
{
  return "interface_only";
}

void InterfaceOnlyLioAlgorithm::Reset()
{
}

ProcessStatus InterfaceOnlyLioAlgorithm::Process(
  const LioInput & input,
  LioOutput * output)
{
  if (!input.lidar || input.imu_samples.empty() || output == nullptr) {
    return ProcessStatus::kInvalidInput;
  }

  return ProcessStatus::kNotImplemented;
}

}  // namespace lio
