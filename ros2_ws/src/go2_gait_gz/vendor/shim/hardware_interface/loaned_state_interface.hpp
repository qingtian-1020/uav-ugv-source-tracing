//
// Minimal stand-in for ros2_control's LoanedStateInterface.
// get_optional() mirrors the Jazzy API used by Estimator / FSM states.
//
#ifndef GO2_GAIT_GZ_SHIM_LOANED_STATE_INTERFACE_HPP
#define GO2_GAIT_GZ_SHIM_LOANED_STATE_INTERFACE_HPP

#include <optional>

namespace hardware_interface
{
class LoanedStateInterface
{
public:
  LoanedStateInterface() = default;
  explicit LoanedStateInterface(const double * value) : value_(value) {}

  [[nodiscard]] double get_value() const { return value_ != nullptr ? *value_ : 0.0; }
  [[nodiscard]] std::optional<double> get_optional() const
  {
    return value_ != nullptr ? std::optional<double>(*value_) : std::nullopt;
  }

private:
  const double * value_{nullptr};
};
}  // namespace hardware_interface

#endif
