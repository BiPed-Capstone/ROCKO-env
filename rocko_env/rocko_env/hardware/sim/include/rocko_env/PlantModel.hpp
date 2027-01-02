#ifndef ROCKO_ENV_PLANT_MODEL
#define ROCKO_ENV_PLANT_MODEL

// What SimPlant.cpp needs from a simulated robot, whichever physics is behind it. Two models:
//   SimPlantModel      (physics:=planar)  forward/back and pitch only, about 30 lines of equations
//   MujocoPlantModel   (physics:=mujoco)  3D: turning, floor contact, wheel slip, obstacles
// Units and signs are those of the real hardware's interfaces (docs/architecture/sim-plant.md §2.1).

#include <string>
#include <vector>

namespace rocko_env
{
namespace sim
{

class PlantModel
{
public:
  virtual ~PlantModel() = default;

  virtual void reset() = 0;  // back to the start of the scenario
  virtual void set_wheel_commands(double left_rad_s, double right_rad_s) = 0;  // what write() does
  virtual void step() = 0;   // advance the physics by kSubStepS
  virtual void update_encoder_outputs(double period_s) = 0;  // once per read(), after its step()s

  virtual double imu_pitch_deg() const = 0;
  virtual double imu_pitch_rate_deg_s() const = 0;
  virtual double left_position_m() const = 0;
  virtual double right_position_m() const = 0;
  virtual double left_velocity_m_s() const = 0;
  virtual double right_velocity_m_s() const = 0;
  virtual double yaw_deg() const {return 0.0;}   // + = turned left (counter-clockwise from above)
  virtual double roll_deg() const {return 0.0;}  // + = leaning right

  virtual double time_s() const = 0;
  virtual bool fallen() const = 0;
  virtual bool state_is_finite() const = 0;

  // For sim/mujoco_viewer.py: the scene, and the numbers that place it. Empty = nothing to draw.
  virtual std::string scene_xml() const {return "";}
  virtual void copy_scene_pose(std::vector<double> & /*pose*/) const {}
};

}  // namespace sim
}  // namespace rocko_env

#endif  // ROCKO_ENV_PLANT_MODEL
