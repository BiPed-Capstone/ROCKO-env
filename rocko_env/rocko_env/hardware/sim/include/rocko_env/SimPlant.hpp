#ifndef ROCKO_ENV_SIM_PLANT
#define ROCKO_ENV_SIM_PLANT

#include <limits>
#include <memory>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

#include "rocko_env/SimPlantModel.hpp"

namespace rocko_env
{
// The simulated robot, as a ros2_control hardware plugin (Tier 3, docs/architecture/sim-plant.md).
// It stands in for BOTH motor plugins and the IMU plugin at once and exports exactly the same 14
// interfaces they do, so the real controllers load against it unchanged:
//   left_wheel_joint, right_wheel_joint: command velocity [rad/s]; states position [m],
//   velocity [m/s], yaw [deg], pitch [deg], roll [deg], pitch_rate [deg/s].
// The physics is in SimPlantModel.hpp (planar, the default) or, with physics:=mujoco,
// MujocoPlantModel.cpp (3D; docs/architecture/mujoco-plant.md). Every physical number is an ESTIMATE, NOT MEASURED.
//
// "Released": the simulated robot is held still at its starting lean until the controllers have
// written a finite command to both wheels, like a person holding it until the controllers are
// running. The physics clock (and every scenario time) starts at that moment.
// Why the hold: controller_manager activates the hardware several seconds BEFORE the controllers
// are spawned (spawning is slow). A plant that began falling at on_activate would already be
// lying on the floor when the cascade started, and a scenario "2 seconds in" would mean nothing.
// Spec: docs/architecture/sim-plant.md §3.6, including the gap between release and the loops
// having a reference.
class SimPlant : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(SimPlant);

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

  sim::SimPlantParams params_;              // filled from the xacro's <param> tags in on_init
  std::unique_ptr<sim::PlantModel> model_;  // the physics, created in on_init
  sim::SimImuOutput imu_;                   // the C-2 rule for a failed IMU read

  // The values the interfaces point at. Commands start NaN = "no controller has written yet".
  double left_command_rad_s_ = kNaN;
  double right_command_rad_s_ = kNaN;
  double left_position_m_ = 0.0;    // [m] each wheel's own encoder, as on the robot
  double right_position_m_ = 0.0;
  double left_velocity_m_s_ = 0.0;  // [m/s]
  double right_velocity_m_s_ = 0.0;
  double pitch_deg_ = kNaN;         // [deg] both joints, as on the robot (one IMU)
  double pitch_rate_deg_s_ = kNaN;  // [deg/s] both joints; the CURRENT rate, no IMU delay (H-6)
  double yaw_deg_ = 0.0;            // [deg] always 0 in the planar model; no controller reads it
  double roll_deg_ = 0.0;           // [deg] the same

  double unintegrated_s_ = 0.0;  // [s] control time not yet turned into 1 ms physics steps (in [-1 ns, 1 ms))
  bool released_ = false;  // false: physics frozen (the hold above); set in write()
  bool fallen_reported_ = false;
  unsigned long clamped_reads_ = 0;  // read()s whose period needed more than kMaxSubStepsPerRead

  // What sim/mujoco_viewer.py draws (physics:=mujoco only). Publishing here, in the control cycle,
  // is fine for a simulator; the real hardware plugins must not do it (CLAUDE.md §6).
  void start_viewer_topics();
  void publish_viewer_pose();

  // Back to the start, standing and held. At activation, and when someone publishes on sim/restart.
  void start_over();
  bool restart_requested();
  // [s] after a restart the robot is held this long, so that the viewer can re-arm the tipover cutoff and the drive
  // command can time out (0.2 s) before it has to balance again.
  static constexpr double kRestartHoldS = 0.5;
  double hold_left_s_ = 0.0;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr restart_subscription_;
  rclcpp::Node::SharedPtr viewer_node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr scene_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pose_publisher_;
  std_msgs::msg::Float64MultiArray pose_message_;
};

}  // namespace rocko_env

#endif  // ROCKO_ENV_SIM_PLANT
