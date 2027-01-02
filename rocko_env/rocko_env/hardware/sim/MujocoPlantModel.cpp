// The 3D simulated ROCKO. What it is and how it was checked: docs/architecture/mujoco-plant.md.

#include "rocko_env/MujocoPlantModel.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace rocko_env
{
namespace sim
{

namespace
{
constexpr int kErrorTextSize = 1000;  // [characters] room for MuJoCo's reason

// Finds a part of the robot by its name in rocko_robot.xml.
mjsElement * find_part(mjSpec * spec, mjtObj type, const char * name)
{
  mjsElement * part = mjs_findElement(spec, type, name);
  if (part == nullptr) {
    throw std::runtime_error(std::string("the scene has no '") + name + "' (see rocko_robot.xml)");
  }
  return part;
}

mjsBody * body_named(mjSpec * spec, const char * name)
{
  return mjs_asBody(find_part(spec, mjOBJ_BODY, name));
}

mjsGeom * geom_named(mjSpec * spec, const char * name)
{
  return mjs_asGeom(find_part(spec, mjOBJ_GEOM, name));
}

void set3(double (&target)[3], double x, double y, double z)
{
  target[0] = x; target[1] = y; target[2] = z;
}

// Gives a body its mass. The XML says how that mass is spread (from the CAD's shapes); the inertia
// grows in proportion, as if every part got heavier by the same factor.
void set_mass(mjsBody * body, const char * name, double mass_kg)
{
  if (!(body->mass > 0) || std::isnan(body->fullinertia[0])) {
    throw std::runtime_error(std::string("'") + name + "' needs an <inertial> with a mass and a fullinertia");
  }
  for (double & inertia : body->fullinertia) {inertia *= mass_kg / body->mass;}
  body->mass = mass_kg;
}

// rocko_robot.xml says how the robot is put together; the sizes and masses come from the xacro, like
// the planar model's, so there is one place to change them.
void apply_parameters(mjSpec * spec, const SimPlantParams & p)
{
  const double r = p.wheel_radius_m;
  const double w = p.wheel_width_m;

  // The body's origin is the middle of the axle, and the robot is upright when its centre of mass is
  // straight above it, seen from the side (y stays as the CAD has it, 2 mm to the left). com_height_m moves that
  // point only: it does not change the spread about it. body_height_m and body_depth_m are for the planar model only.
  mjsBody * body = body_named(spec, "base_link");
  set_mass(body, "base_link", p.body_mass_kg);
  body->ipos[0] = 0.0;
  body->ipos[2] = p.com_height_m;

  // The wheels' pictures keep the CAD's size (60 mm radius) whatever r and w are.
  for (const char * side : {"left", "right"}) {
    const std::string name = std::string(side) + "_wheel";
    mjsBody * wheel = body_named(spec, name.c_str());
    const double y = (side[0] == 'l' ? 0.5 : -0.5) * p.wheel_separation_m;
    set3(wheel->pos, 0.0, y, 0.0);
    set_mass(wheel, name.c_str(), p.wheel_mass_kg);
    mjsGeom * tyre = geom_named(spec, (name + "_tyre").c_str());
    set3(tyre->size, r, w / 2, r);
    // The tyre outranks the floor (priority in rocko_robot.xml), so this is THE friction.
    tyre->friction[0] = p.floor_friction;
  }

  set3(spec->option.gravity, 0.0, 0.0, -p.gravity_m_s2);
  spec->option.timestep = kSubStepS;
}
}  // namespace

MujocoPlantModel::MujocoPlantModel(const SimPlantParams & params, const std::string & scene_dir)
: p_(params), derived_(derive(params)), m_(nullptr, mj_deleteModel), d_(nullptr, mj_deleteData),
  lean_history_(static_cast<std::size_t>(params.imu_delay_max_ms) + 1, 0.0)
{
  const std::string path = scene_dir + "/" + p_.world + ".xml";
  char error[kErrorTextSize] = "";
  std::unique_ptr<mjSpec, void (*)(mjSpec *)> spec(
    mj_parseXML(path.c_str(), nullptr, error, kErrorTextSize), mj_deleteSpec);
  if (!spec) {
    throw std::runtime_error("could not read scene " + path + ": " + error);
  }
  apply_parameters(spec.get(), p_);
  m_.reset(mj_compile(spec.get(), nullptr));
  if (!m_) {
    throw std::runtime_error("could not build scene " + path + ": " + mjs_getError(spec.get()));
  }
  d_.reset(mj_makeData(m_.get()));

  // The finished scene as text, for the viewer. MuJoCo says how much room it needs if it was short.
  std::vector<char> text(1 << 20);
  int needed =
    mj_saveXMLString(spec.get(), text.data(), static_cast<int>(text.size()), error, kErrorTextSize);
  if (needed > 0) {
    text.resize(static_cast<std::size_t>(needed) + 1);
    needed =
      mj_saveXMLString(spec.get(), text.data(), static_cast<int>(text.size()), error, kErrorTextSize);
  }
  if (needed != 0) {
    throw std::runtime_error(std::string("could not write the scene for the viewer: ") + error);
  }
  scene_xml_ = text.data();

  body_id_ = mj_name2id(m_.get(), mjOBJ_BODY, "base_link");
  const int base_joint = mj_name2id(m_.get(), mjOBJ_JOINT, "base_free");
  if (base_joint < 0) {throw std::runtime_error("the scene has no 'base_free' joint");}
  base_q_ = m_->jnt_qposadr[base_joint];
  base_v_ = m_->jnt_dofadr[base_joint];
  left_ = find_wheel("left_wheel_joint", "left_motor");
  right_ = find_wheel("right_wheel_joint", "right_motor");
  reset();
}

MujocoPlantModel::Wheel MujocoPlantModel::find_wheel(const char * joint, const char * motor) const
{
  const int joint_id = mj_name2id(m_.get(), mjOBJ_JOINT, joint);
  const int motor_id = mj_name2id(m_.get(), mjOBJ_ACTUATOR, motor);
  if (joint_id < 0 || motor_id < 0) {
    throw std::runtime_error(std::string("the scene has no ") + joint + " or no " + motor);
  }
  Wheel wheel;
  wheel.body_id = m_->jnt_bodyid[joint_id];
  wheel.angle_index = m_->jnt_qposadr[joint_id];
  wheel.speed_index = m_->jnt_dofadr[joint_id];
  wheel.motor_index = motor_id;
  return wheel;
}

void MujocoPlantModel::reset()
{
  mj_resetData(m_.get(), d_.get());
  // Standing on its wheels at the origin, leaning by initial_pitch_deg (exported sign convention).
  const double lean = deg_to_rad(p_.initial_pitch_deg) * p_.pitch_sign;
  double * q = d_->qpos + base_q_;
  q[0] = 0.0; q[1] = 0.0; q[2] = p_.wheel_radius_m;
  q[3] = std::cos(lean / 2); q[4] = 0.0; q[5] = std::sin(lean / 2); q[6] = 0.0;  // turn about y
  for (Wheel * wheel : {&left_, &right_}) {
    d_->qpos[wheel->angle_index] = -lean;  // the wheel has not turned on the floor, the body has
    wheel->duty = 0.0;
    wheel->last_travel_m = wheel_travel_m(*wheel);
    wheel->velocity_m_s = 0.0;
  }
  mj_forward(m_.get(), d_.get());

  std::fill(lean_history_.begin(), lean_history_.end(), lean);
  history_head_ = 0;
  time_s_ = 0.0;
  impulse_applied_ = false;
  fallen_ = false;
}

void MujocoPlantModel::set_wheel_commands(double left_rad_s, double right_rad_s)
{
  left_.duty = write_path_duty(left_rad_s, p_.model_write_quirks);
  right_.duty = write_path_duty(right_rad_s, p_.model_write_quirks);
}

// One motor and its belt, as in the planar model's net_torque_Nm(), which does both wheels at once
// (hence the halves of its two-wheel friction numbers).
double MujocoPlantModel::wheel_torque_Nm(const Wheel & wheel) const
{
  const double speed = d_->qvel[wheel.speed_index];  // [rad/s] of the wheel relative to the body
  double motor = 0.0;
  if (!p_.disable_torque) {
    motor = p_.belt_ratio * motor_output_torque(p_, wheel.duty, p_.belt_ratio * speed);
  }
  const double friction = 0.5 * derived_.b * speed +
    0.5 * p_.coulomb_friction_Nm * std::tanh(speed / kCoulombSmoothingRadPerSec);
  return motor - friction;
}

void MujocoPlantModel::step()
{
  if (!impulse_applied_ && p_.impulse_time_s >= 0.0 && time_s_ >= p_.impulse_time_s) {
    // The push adds to the body's lean rate only. Wheel speeds are relative to the body, so they
    // drop by the same amount to leave the wheels' speed over the floor as it was.
    const double push = deg_to_rad(p_.impulse_angular_velocity_deg_per_s) * p_.pitch_sign;
    d_->qvel[base_v_ + 4] += push;
    d_->qvel[left_.speed_index] -= push;
    d_->qvel[right_.speed_index] -= push;
    impulse_applied_ = true;
  }

  // MuJoCo applies each torque to the wheel and the opposite torque to the body.
  d_->ctrl[left_.motor_index] = wheel_torque_Nm(left_);
  d_->ctrl[right_.motor_index] = wheel_torque_Nm(right_);
  mj_step(m_.get(), d_.get());
  mj_kinematics(m_.get(), d_.get());  // mj_step leaves the body's rotation matrix one step old
  time_s_ += kSubStepS;

  history_head_ = (history_head_ + 1) % lean_history_.size();
  lean_history_[history_head_] = lean_rad();
  // Unlike the planar model nothing is frozen here: the body really lands on the floor.
  // How far the body's z axis is from straight up, so that falling sideways counts too.
  const double up = d_->xmat[9 * body_id_ + 8];
  if (up <= std::cos(deg_to_rad(p_.fallen_pitch_deg))) {fallen_ = true;}
}

double MujocoPlantModel::wheel_travel_m(const Wheel & wheel) const
{
  return p_.encoder_sign * p_.wheel_radius_m * d_->qpos[wheel.angle_index];
}

// The motor plugin's WheelVelocityFilter (WheelEncoder.hpp), once per wheel. Same as
// SimPlantModel::update_encoder_outputs().
void MujocoPlantModel::update_encoder(Wheel & wheel, double period_s)
{
  if (!p_.model_encoder_node) {
    wheel.velocity_m_s = p_.encoder_sign * p_.wheel_radius_m * d_->qvel[wheel.speed_index];
    return;
  }
  if (period_s > 0.0) {
    const double now_m = wheel_travel_m(wheel);
    const double sample_m_s = (now_m - wheel.last_travel_m) / period_s;
    wheel.velocity_m_s =
      (1 - kEncoderFilterAlpha) * wheel.velocity_m_s + kEncoderFilterAlpha * sample_m_s;
    wheel.last_travel_m = now_m;
  }
}

void MujocoPlantModel::update_encoder_outputs(double period_s)
{
  update_encoder(left_, period_s);
  update_encoder(right_, period_s);
}

double MujocoPlantModel::imu_pitch_deg() const
{
  const std::size_t n = lean_history_.size();
  const std::size_t delay = static_cast<std::size_t>(p_.imu_delay_ms);
  const double delayed_lean = lean_history_[(history_head_ + n - delay) % n];
  return p_.pitch_sign * rad_to_deg(delayed_lean) + p_.imu_pitch_bias_deg;
}

double MujocoPlantModel::imu_pitch_rate_deg_s() const
{
  return p_.pitch_sign * rad_to_deg(lean_rate_rad_s());
}

// The three angles, from the body's rotation matrix R (row-major: R[6], R[7], R[8] are how much the
// body's x, y and z axes point up). `up` keeps them continuous when the body falls past 90 deg forward or back.
// When it falls past 90 deg SIDEWAYS, lean and yaw jump by 180 deg: three angles cannot avoid that.
double MujocoPlantModel::lean_rad() const
{
  const double * R = d_->xmat + 9 * body_id_;
  return std::atan2(-R[6], std::copysign(std::hypot(R[7], R[8]), R[8]));
}

double MujocoPlantModel::yaw_deg() const
{
  const double * R = d_->xmat + 9 * body_id_;
  const double up = std::copysign(1.0, R[8]);
  return rad_to_deg(std::atan2(up * R[3], up * R[0]));
}

double MujocoPlantModel::roll_deg() const
{
  const double * R = d_->xmat + 9 * body_id_;
  const double up = std::copysign(1.0, R[8]);
  return rad_to_deg(std::atan2(up * R[7], up * R[8]));
}

// MuJoCo gives the body's turning rate about its own axes, which is what a gyro bolted to it reads.
double MujocoPlantModel::lean_rate_rad_s() const {return d_->qvel[base_v_ + 4];}

double MujocoPlantModel::x_m() const {return d_->qpos[base_q_];}
double MujocoPlantModel::y_m() const {return d_->qpos[base_q_ + 1];}
double MujocoPlantModel::z_m() const {return d_->qpos[base_q_ + 2];}

// MuJoCo keeps the inertia along three axes of its own (iquat); this is its part about our y axis.
double MujocoPlantModel::inertia_about_y(int body_id) const
{
  double axes[9];
  mju_quat2Mat(axes, m_->body_iquat + 4 * body_id);
  const double * inertia = m_->body_inertia + 3 * body_id;
  return inertia[0] * axes[3] * axes[3] + inertia[1] * axes[4] * axes[4] + inertia[2] * axes[5] * axes[5];
}

bool MujocoPlantModel::state_is_finite() const
{
  const auto finite = [](double v) {return std::isfinite(v);};
  // MuJoCo resets a simulation that blows up and only counts a warning, so look at the count too.
  return std::all_of(d_->qpos, d_->qpos + m_->nq, finite) &&
         std::all_of(d_->qvel, d_->qvel + m_->nv, finite) &&
         d_->warning[mjWARN_BADQPOS].number == 0 && d_->warning[mjWARN_BADQVEL].number == 0 &&
         d_->warning[mjWARN_BADQACC].number == 0;
}

void MujocoPlantModel::copy_scene_pose(std::vector<double> & pose) const
{
  pose.assign(d_->qpos, d_->qpos + m_->nq);
}

}  // namespace sim
}  // namespace rocko_env
