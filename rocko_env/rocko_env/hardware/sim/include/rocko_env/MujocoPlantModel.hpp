#ifndef ROCKO_ENV_MUJOCO_PLANT_MODEL
#define ROCKO_ENV_MUJOCO_PLANT_MODEL

// The 3D physics of the simulated ROCKO (physics:=mujoco). MuJoCo (https://mujoco.org) moves the
// bodies and works out the floor contact; the motors, the write() copy, the encoder filter and the
// IMU delay are the planar model's, so the two models differ only in the mechanics.
// Explained in docs/architecture/mujoco-plant.md. No ROS types, so tools/mujoco_plant_model_test.cpp
// can call it directly.
//
// Axes: x = sim-forward (the way a positive wheel command drives), y = left, z = up.
// EVERY PHYSICAL NUMBER IS STILL AN ESTIMATE, NOT MEASURED. 3D does not make them any truer.

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include "rocko_env/PlantModel.hpp"
#include "rocko_env/SimPlantModel.hpp"

namespace rocko_env
{
namespace sim
{

class MujocoPlantModel : public PlantModel
{
public:
  // Loads <scene_dir>/<params.world>.xml and gives its robot the sizes and masses in `params`.
  // Throws std::runtime_error, with MuJoCo's reason, if the scene does not load.
  // Call invalid_reason(params) first, as for SimPlantModel.
  MujocoPlantModel(const SimPlantParams & params, const std::string & scene_dir);

  void reset() override;
  void set_wheel_commands(double left_rad_s, double right_rad_s) override;
  void step() override;
  void update_encoder_outputs(double period_s) override;

  double imu_pitch_deg() const override;
  double imu_pitch_rate_deg_s() const override;
  double left_position_m() const override {return wheel_travel_m(left_);}
  double right_position_m() const override {return wheel_travel_m(right_);}
  double left_velocity_m_s() const override {return left_.velocity_m_s;}
  double right_velocity_m_s() const override {return right_.velocity_m_s;}
  double yaw_deg() const override;
  double roll_deg() const override;

  double time_s() const override {return time_s_;}
  bool fallen() const override {return fallen_;}
  bool state_is_finite() const override;
  std::string scene_xml() const override {return scene_xml_;}
  void copy_scene_pose(std::vector<double> & pose) const override;

  // ---- What only a simulator knows: for the unit test. ----
  double lean_rad() const;          // + = toward sim-forward; the planar model's psi
  double lean_rate_rad_s() const;   // the planar model's psi_dot
  double x_m() const;               // axle centre, in the world
  double y_m() const;
  double z_m() const;
  // How hard it is to turn about the y axis, about each part's own centre of mass (the CAD's numbers, scaled).
  double body_pitch_inertia_kg_m2() const {return inertia_about_y(body_id_);}
  double wheel_spin_inertia_kg_m2() const {return inertia_about_y(left_.body_id);}

private:
  struct Wheel
  {
    int body_id = 0;
    int angle_index = 0;       // where MuJoCo keeps this wheel's angle (d->qpos)
    int speed_index = 0;       // ... its speed (d->qvel)
    int motor_index = 0;       // ... and its motor torque (d->ctrl)
    double duty = 0.0;         // [-1, 1] held since the last set_wheel_commands()
    double last_travel_m = 0.0;  // [m] encoder position at the previous update_encoder_outputs()
    double velocity_m_s = 0.0;   // [m/s] the exported, filtered velocity
  };

  Wheel find_wheel(const char * joint, const char * motor) const;
  double inertia_about_y(int body_id) const;
  double wheel_travel_m(const Wheel & wheel) const;  // [m] relative to the body, as an encoder sees
  double wheel_torque_Nm(const Wheel & wheel) const;
  void update_encoder(Wheel & wheel, double period_s);

  SimPlantParams p_;
  DerivedParams derived_;
  std::string scene_xml_;
  std::unique_ptr<mjModel, void (*)(mjModel *)> m_;  // the robot and the scene: constant
  std::unique_ptr<mjData, void (*)(mjData *)> d_;    // positions and speeds: change every step
  int body_id_ = 0;
  int base_q_ = 0;  // where the body's position and orientation start in d_->qpos
  int base_v_ = 0;  // ... and its velocity in d_->qvel
  Wheel left_;
  Wheel right_;

  double time_s_ = 0.0;
  bool impulse_applied_ = false;
  bool fallen_ = false;
  std::vector<double> lean_history_;  // [rad] the last imu_delay_max_ms + 1 leans, a ring
  std::size_t history_head_ = 0;      // the newest
};

}  // namespace sim
}  // namespace rocko_env

#endif  // ROCKO_ENV_MUJOCO_PLANT_MODEL
