//
// Minimal stand-in for ros2_control's LoanedCommandInterface.
// The gait core only needs set_value()/get_value(); backing storage lives in
// the Gazebo plugin.
//
#ifndef GO2_GAIT_GZ_SHIM_LOANED_COMMAND_INTERFACE_HPP
#define GO2_GAIT_GZ_SHIM_LOANED_COMMAND_INTERFACE_HPP

namespace hardware_interface
{
class LoanedCommandInterface
{
public:
  LoanedCommandInterface() = default;
  explicit LoanedCommandInterface(double * value) : value_(value) {}

  // ros2_control 的 set_value 返回 return_type，调用处写成 std::ignore = ...；
  // 这里返回 int 0 保持同样的写法可用。
  int set_value(double value) { if (value_ != nullptr) { *value_ = value; } return 0; }
  [[nodiscard]] double get_value() const { return value_ != nullptr ? *value_ : 0.0; }

private:
  double * value_{nullptr};
};
}  // namespace hardware_interface

#endif
