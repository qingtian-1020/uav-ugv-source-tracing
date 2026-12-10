//
// Minimal stand-in for control_input_msgs/msg/Inputs.
// The Gazebo plugin receives the same five fields over a gz topic, so the
// vendored FSM code does not need a ROS message package.
//
#ifndef GO2_GAIT_GZ_SHIM_INPUTS_HPP
#define GO2_GAIT_GZ_SHIM_INPUTS_HPP

#include <cstdint>

namespace control_input_msgs
{
namespace msg
{
struct Inputs
{
  std::uint8_t command{0};
  double lx{0.0};
  double ly{0.0};
  double rx{0.0};
  double ry{0.0};
};
}  // namespace msg
}  // namespace control_input_msgs

#endif
