// Host test of the 3D simulated robot (MujocoPlantModel): no ROS graph, no controllers, no real time.
// Part 1: where the planar model applies (straight line, level floor, no slip) the two must agree.
// Part 2: what only the 3D model has: turning, slip, landing on the floor, scenes.
// It says the model is built as intended. It says nothing about the real robot.
//
// Needs MuJoCo (apt: ros-jazzy-mujoco-vendor). From the repo root:
//   tools/run_mujoco_plant_test.sh

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

#include "rocko_env/MujocoPlantModel.hpp"

using rocko_env::sim::MujocoPlantModel;
using rocko_env::sim::SimPlantModel;
using rocko_env::sim::SimPlantParams;
using rocko_env::sim::invalid_reason;
using rocko_env::sim::rad_to_deg;

static int failures = 0;
static std::string scenes;  // the folder with flat.xml, from the command line

static void check(bool ok, const char * what)
{
  std::printf("%s %s\n", ok ? "ok   " : "FAIL ", what);
  if (!ok) {++failures;}
}
static void near(double got, double expected, double tolerance, const char * what)
{
  const bool ok = std::abs(got - expected) <= tolerance;
  std::printf("%s %s: got %.5g, expected %.5g +/- %.2g\n", ok ? "ok   " : "FAIL ", what, got, expected, tolerance);
  if (!ok) {++failures;}
}

// The planar model's body is a uniform box and its wheels are solid discs; the 3D one's inertias come from the
// CAD. To compare the mechanics alone, this gives the planar model the same inertias, through the settings it has.
static SimPlantParams with_cad_inertia(SimPlantParams p)
{
  const MujocoPlantModel solid(p, scenes);
  // A box with no depth has m h^2 / 12.
  p.body_height_m = std::sqrt(12.0 * solid.body_pitch_inertia_kg_m2() / p.body_mass_kg);
  p.body_depth_m = 0.0;
  // The wheel's mass enters the planar equations only as (mass + inertia / r^2), and a disc has inertia m r^2 / 2:
  // this mass gives the same sum.
  const double r = p.wheel_radius_m;
  p.wheel_mass_kg = (p.wheel_mass_kg + solid.wheel_spin_inertia_kg_m2() / (r * r)) / 1.5;
  return p;
}

// Runs both models on the same commands for `ms` and returns the largest differences.
struct Difference {double lean_deg = 0; double travel_m = 0; double velocity_m_s = 0; double pitch_deg = 0;};
static Difference compare(const SimPlantParams & p, double command_rad_s, int ms)
{
  SimPlantModel planar(with_cad_inertia(p));
  MujocoPlantModel solid(p, scenes);
  Difference most;
  const auto keep = [](double & worst, double a, double b) {worst = std::max(worst, std::abs(a - b));};
  for (int i = 1; i <= ms; ++i) {
    planar.set_wheel_commands(command_rad_s, command_rad_s);
    solid.set_wheel_commands(command_rad_s, command_rad_s);
    planar.step();
    solid.step();
    if (i % 10 == 0) {planar.update_encoder_outputs(0.01); solid.update_encoder_outputs(0.01);}
    keep(most.lean_deg, rad_to_deg(planar.state().psi), rad_to_deg(solid.lean_rad()));
    keep(most.travel_m, planar.left_position_m(), solid.left_position_m());
    keep(most.velocity_m_s, planar.left_velocity_m_s(), solid.left_velocity_m_s());
    keep(most.pitch_deg, planar.imu_pitch_deg(), solid.imu_pitch_deg());
  }
  return most;
}

static void agrees(const SimPlantParams & p, double command, int ms, double lean_tolerance_deg, const char * what)
{
  const Difference d = compare(p, command, ms);
  const bool ok = d.lean_deg <= lean_tolerance_deg && d.pitch_deg <= lean_tolerance_deg &&
    d.travel_m <= 0.005 && d.velocity_m_s <= 0.02;
  std::printf(
    "%s agrees with the planar model, %s: largest difference lean %.3f deg, exported pitch %.3f deg, "
    "wheel travel %.2g m, exported velocity %.2g m/s\n", ok ? "ok   " : "FAIL ", what, d.lean_deg, d.pitch_deg,
    d.travel_m, d.velocity_m_s);
  if (!ok) {++failures;}
}

static double time_to_fall_s(rocko_env::sim::PlantModel & model, double limit_deg)
{
  while (std::abs(model.imu_pitch_deg()) < limit_deg && model.time_s() < 10.0) {model.step();}
  return model.time_s();
}

int main(int argc, char ** argv)
{
  if (argc != 2) {std::printf("usage: %s <scene folder>\n", argv[0]); return 2;}
  scenes = argv[1];

  // ---- 1. Agreement with the planar model ----
  SimPlantParams p;
  p.physics = "mujoco";
  p.initial_pitch_deg = 2.0;
  agrees(p, 0.0, 400, 0.5, "falling from 2 deg, wheels commanded 0");
  p.disable_torque = true;
  agrees(p, 0.0, 400, 0.5, "falling from 2 deg, no motor torque");
  {
    SimPlantModel planar(with_cad_inertia(p));
    MujocoPlantModel solid(p, scenes);
    near(time_to_fall_s(solid, 35), time_to_fall_s(planar, 35), 0.005, "time to fall from 2 to 35 deg [s]");
  }
  p = SimPlantParams{};
  p.physics = "mujoco";
  agrees(p, 10.0, 300, 0.5, "upright, both wheels commanded 10 rad/s");
  agrees(p, -40.0, 200, 0.5, "upright, both wheels commanded -40 rad/s");
  p.impulse_time_s = 0.05;
  p.impulse_angular_velocity_deg_per_s = 100.0;
  agrees(p, 0.0, 250, 0.5, "a 100 deg/s push at 0.05 s");
  p = SimPlantParams{};
  p.physics = "mujoco";
  p.initial_pitch_deg = 2.0;
  p.body_mass_kg = 2.6; p.com_height_m = 0.26; p.motor_stall_torque_Nm = 0.54; p.imu_delay_ms = 26;
  agrees(p, 20.0, 300, 0.5, "a heavier, taller robot with weaker motors (the parameters reach the scene)");

  // ---- 2. Only in 3D ----
  p = SimPlantParams{};
  p.physics = "mujoco";
  {
    MujocoPlantModel robot(p, scenes);
    for (int i = 0; i < 1000; ++i) {robot.step();}
    near(rad_to_deg(robot.lean_rad()), 0.0, 0.01, "left alone upright, it is still upright after 1 s [deg]");
    near(robot.z_m(), p.wheel_radius_m, 0.0005, "its axle sits one wheel radius above the floor [m]");
  }
  {
    MujocoPlantModel robot(p, scenes);
    robot.set_wheel_commands(-15.0, 15.0);  // left back, right forward: a left turn
    for (int i = 0; i < 500; ++i) {robot.step(); robot.update_encoder_outputs(0.001);}
    check(robot.yaw_deg() > 20.0, "left wheel back and right wheel forward turns it left (yaw goes up)");
    near(std::hypot(robot.x_m(), robot.y_m()), 0.0, 0.01, "turning on the spot stays on the spot [m]");
    check(
      robot.left_velocity_m_s() < 0 && robot.right_velocity_m_s() > 0, "each encoder reports its own wheel");
    // Rolling without slip: each wheel travels yaw * half the wheel separation.
    near(
      robot.right_position_m() - robot.left_position_m(),
      rocko_env::sim::deg_to_rad(robot.yaw_deg()) * p.wheel_separation_m, 0.02,
      "the encoders' difference matches the turn [m]");
  }
  {
    // Distance the wheels claim minus distance covered, after 0.2 s of one command. The encoder turns
    // with the body too, so the body's lean is added back.
    const auto slip_m = [](double friction, double command) {
        SimPlantParams q;
        q.physics = "mujoco";
        q.floor_friction = friction;
        MujocoPlantModel robot(q, scenes);
        robot.set_wheel_commands(command, command);
        for (int i = 0; i < 200; ++i) {robot.step();}
        return robot.left_position_m() + q.wheel_radius_m * robot.lean_rad() - robot.x_m();
      };
    near(slip_m(1.0, 40.0), 0.0, 0.005, "a third of full command on a grippy floor: almost no slip [m]");
    check(slip_m(0.1, 40.0) > 0.05, "the same on a slippery floor (friction 0.1): the wheels spin");
    // The estimated motors can push with about 35 N (2 x 0.775 N m x 1.355 / 0.06 m) and the robot weighs
    // about 25.5 N, so with friction 1.0 full power must break the tyres loose. The planar model cannot.
    check(slip_m(1.0, 119.0) > 0.05, "full command spins the wheels even on a grippy floor");
  }
  {
    SimPlantParams q = p;
    q.initial_pitch_deg = 5.0;
    q.disable_torque = true;
    MujocoPlantModel robot(q, scenes);
    for (int i = 0; i < 4000; ++i) {robot.step();}
    check(robot.fallen(), "with no torque it falls");
    const double lean = std::abs(rad_to_deg(robot.lean_rad()));
    check(lean > 70 && lean < 110, "and ends up lying on the floor, not through it");
    check(robot.state_is_finite(), "and the simulation is still healthy");
    robot.reset();
    near(robot.imu_pitch_deg(), 5.0, 1e-9, "reset() stands it back up at the starting pitch [deg]");
    check(!robot.fallen() && robot.time_s() == 0.0, "reset() clears the fall and the clock");
  }
  {
    // The mass settings scale the CAD's inertia; the height of the centre of mass leaves it alone.
    SimPlantParams q = p;
    const double inertia = MujocoPlantModel(q, scenes).body_pitch_inertia_kg_m2();
    q.body_mass_kg = 3 * p.body_mass_kg;
    near(MujocoPlantModel(q, scenes).body_pitch_inertia_kg_m2(), 3 * inertia, 1e-9, "three times the mass, three times the inertia [kg m^2]");
    q = p;
    q.com_height_m = 0.28;
    near(MujocoPlantModel(q, scenes).body_pitch_inertia_kg_m2(), inertia, 1e-9, "a higher centre of mass, the same inertia [kg m^2]");
  }
  {
    // The viewer gets the scene as one text and has none of our files: the CAD's shapes must be in it.
    const std::string scene = MujocoPlantModel(p, scenes).scene_xml();
    char error[500] = "";
    mjSpec * spec = mj_parseXMLString(scene.c_str(), nullptr, error, sizeof(error));
    mjModel * model = spec ? mj_compile(spec, nullptr) : nullptr;
    check(model != nullptr && model->nmesh > 10, "the scene text alone rebuilds the scene, CAD shapes included");
    if (model != nullptr) {
      bool only_looks = true;
      for (int i = 0; i < model->ngeom; ++i) {
        if (model->geom_group[i] == 1) {only_looks &= model->geom_contype[i] == 0 && model->geom_conaffinity[i] == 0;}
      }
      check(only_looks, "what you see touches nothing (group 1)");
      near(mj_getTotalmass(model), p.body_mass_kg + 2 * p.wheel_mass_kg, 1e-6, "and weigh nothing: total mass [kg]");
      std::printf("      the scene text is %.2f MB\n", scene.size() / 1e6);
    }
    mj_deleteModel(model);
    mj_deleteSpec(spec);
  }
  {
    SimPlantParams q = p;
    q.world = "bumps";
    check(invalid_reason(q) == nullptr, "the scene name 'bumps' is accepted");
    MujocoPlantModel robot(q, scenes);
    check(robot.scene_xml().find("threshold") != std::string::npos, "the bumps scene loads");
    q.world = "terrain";
    MujocoPlantModel on_terrain(q, scenes);
    check(on_terrain.scene_xml().find("bump_20mm") != std::string::npos, "the terrain scene loads");
    q.world = "../secrets";
    check(invalid_reason(q) != nullptr, "a path as a scene name is refused");
    q.world = "no_such_scene";
    bool refused = false;
    try {MujocoPlantModel missing(q, scenes);} catch (const std::runtime_error &) {refused = true;}
    check(refused, "a scene that does not exist is refused");
    q = p;
    q.physics = "mujocoo";
    check(invalid_reason(q) != nullptr, "a misspelled physics is refused");
  }

  if (failures != 0) {std::printf("%d check(s) FAILED\n", failures); return 1;}
  std::printf("all MujocoPlantModel tests passed\n");
  return 0;
}
