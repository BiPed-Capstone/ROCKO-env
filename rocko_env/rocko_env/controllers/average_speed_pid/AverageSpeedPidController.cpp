// The velocity loop on the average wheel speed. What and why: AverageSpeedPidController.hpp.

#include "rocko_env/AverageSpeedPidController.hpp"

#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace rocko_env
{
// Memory is set aside here, so that activating allocates nothing (CLAUDE.md section 6).
controller_interface::CallbackReturn AverageSpeedPidController::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  const auto result = PidController::on_configure(previous_state);  // reads the YAML into params_
  if (result != controller_interface::CallbackReturn::SUCCESS) {return result;}

  // Averaging only makes sense for wheel speeds: refuse a YAML that asks for anything else.
  if (params_.reference_and_state_interfaces != std::vector<std::string>{"velocity"} ||
    params_.use_external_measured_states)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "AverageSpeedPidController needs reference_and_state_interfaces: [\"velocity\"] and "
      "use_external_measured_states: false");
    return controller_interface::CallbackReturn::ERROR;
  }
  average_ = std::make_shared<hardware_interface::StateInterface>("avg", "velocity");
  wheel_speeds_.reserve(dof_);
  return result;
}

controller_interface::CallbackReturn AverageSpeedPidController::on_activate(
  const rclcpp_lifecycle::State & previous_state)
{
  // controller_manager fills state_interfaces_ again before every activation. Swap: the real speeds
  // go to wheel_speeds_, and state_interfaces_ becomes the empty vector with room for the averages.
  wheel_speeds_.clear();
  state_interfaces_.swap(wheel_speeds_);
  for (std::size_t i = 0; i < wheel_speeds_.size(); ++i) {
    state_interfaces_.emplace_back(average_);
  }
  // No average yet: the stock controller skips its output while the measurement is NaN.
  (void)average_->set_value(std::numeric_limits<double>::quiet_NaN());
  update_average();
  return PidController::on_activate(previous_state);
}

controller_interface::CallbackReturn AverageSpeedPidController::on_deactivate(
  const rclcpp_lifecycle::State & previous_state)
{
  wheel_speeds_.clear();  // hand the real interfaces back
  return PidController::on_deactivate(previous_state);
}

controller_interface::return_type AverageSpeedPidController::update_and_write_commands(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  update_average();
  return PidController::update_and_write_commands(time, period);
}

// A speed that cannot be read this cycle leaves the last average in place, which is what the stock
// controller does with a measurement it cannot read. A NaN speed makes the average NaN, and the stock
// controller then leaves BOTH wheels' target leans at their last value.
// Not covered: an encoder that stops counting reads 0.0, not NaN (docs/architecture/encoders-in-cpp.md).
// The average is then half the true speed, and nothing notices.
void AverageSpeedPidController::update_average()
{
  double sum_m_s = 0.0;
  for (const auto & wheel_speed : wheel_speeds_) {
    const auto reading = wheel_speed.get_optional();
    if (!reading.has_value()) {return;}
    sum_m_s += reading.value();
  }
  (void)average_->set_value(sum_m_s / static_cast<double>(wheel_speeds_.size()));
}
}  // namespace rocko_env

PLUGINLIB_EXPORT_CLASS(
  rocko_env::AverageSpeedPidController, controller_interface::ChainableControllerInterface)
