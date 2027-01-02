#ifndef ROCKO_ENV__AVERAGE_SPEED_PID_CONTROLLER_HPP_
#define ROCKO_ENV__AVERAGE_SPEED_PID_CONTROLLER_HPP_

#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "pid_controller/pid_controller.hpp"

namespace rocko_env
{
/**
 * The velocity loop of the balance cascade (velocity_pid_controller): the stock pid_controller, with
 * ONE change. Every wheel's PID is given the AVERAGE speed of both wheels [m/s] instead of its own.
 *
 * Why (finding H-14): this loop makes a robot that is too fast lean back, and the wheels must speed
 * UP to do that. That is right for the whole robot. For one wheel that is faster than the other it is
 * wrong: it speeds that wheel up, slows the other one down, and the robot spins faster and faster.
 * The average speed is the robot's forward speed, so turning no longer reaches this loop. Turning
 * comes from the feedforward alone (DiffDriveController.py).
 *
 * How: the stock controller reads its measurements from state_interfaces_. At activation this class
 * keeps the real wheel speeds for itself and puts its own "average" interface there, once per wheel.
 * Gains, clamps, references and topics are the stock controller's. In controller_state the feedback
 * of both wheels is therefore the average.
 */
class AverageSpeedPidController : public pid_controller::PidController
{
public:
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void update_average();

  std::vector<hardware_interface::LoanedStateInterface> wheel_speeds_;  // [m/s] the real ones
  hardware_interface::StateInterface::SharedPtr average_;  // [m/s] what the stock controller reads
};
}  // namespace rocko_env

#endif  // ROCKO_ENV__AVERAGE_SPEED_PID_CONTROLLER_HPP_
