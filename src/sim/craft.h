#pragma once

#include "util/vector.h"

// Simulated airframes in SI units: earth north/east/down, body
// forward/right/down. They deliberately share no attitude or vector helpers
// with the firmware, so a sign error there cannot cancel out here.
static constexpr double SIM_DT = 0.001; // seconds per step
static constexpr double SIM_GRAVITY = 9.80665;

struct rigid_body_t {
  double position[3] = {};
  double velocity[3] = {};
  double acceleration[3] = {};
  double omega[3] = {};
  double q[4] = {1, 0, 0, 0};
  double rotation[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}; // body to earth
  double wind[3] = {};
  double accel_scale = 1; // accelerometer reading per true specific force

  void set_attitude(double roll, double pitch, double yaw); // radians, pitch positive nose-up
  void update_rotation();
  void integrate_attitude(); // omega over one step
  void integrate_position(); // acceleration over one step

  double heading() const; // radians

  // Gyro (rad/s) and accelerometer (g) in the firmware's axes: roll right,
  // pitch nose-down, yaw right, and force left/back/up.
  void imu_sample(vec3_t &gyro, vec3_t &accel) const;
};

// Airframes are lists of parameters, so that files and the fit can name them.
template <typename airframe_t>
struct airframe_parameter_t {
  const char *name;
  double airframe_t::*value;
};
#define AIRFRAME_MEMBER(name) double name;

// An X quad. Thrust follows the square of the motor speed, which follows its
// command with a first-order lag. Rotation is Euler's rigid-body equation with
// linear damping; translation adds linear airspeed drag. In kg, N per motor at
// unit speed, m from the center to a motor along X and Y, kg m^2, Nm per N of
// thrust, Nm/(rad/s), 1/s and s.
#define MULTIROTOR_AIRFRAME(P)                     \
  P(mass) P(max_thrust) P(arm)                     \
  P(inertia_roll) P(inertia_pitch) P(inertia_yaw)  \
  P(reaction_torque) P(rotational_damping) P(drag) \
  P(motor_lag)

struct multirotor_airframe_t {
  MULTIROTOR_AIRFRAME(AIRFRAME_MEMBER)
};

struct multirotor_t : rigid_body_t {
  multirotor_airframe_t airframe;

  double speed[4] = {};
  double ground_tilt = 0; // radians the ground rolls a resting vehicle

  explicit multirotor_t(const multirotor_airframe_t &config) : airframe(config) {}

  // Motor commands 0-1 at back left, front left, back right, front right;
  // negative is off. Flat ground stops a descent at up to 3 g, as landing gear
  // does, without bounce, and supports the vehicle until thrust lifts it.
  void step(const float motors[4]);

private:
  void rest_on_slope();
};

// Aerodynamics per unit mass and inertia, as flight logs show them: forces are
// accelerations over airspeed^2 (1/m), moments angular accelerations over
// airspeed^2 or over airspeed * rate. Controls are -1..1 of surface travel:
// aileron positive rolling right, elevator nose-down and rudder yawing right.
//
// lift_slope is over angle of attack (rad), stall_angle where it ends,
// drag_induced over lift^2, pitch_lift over lift and *_slip over sideslip.
// Static thrust acceleration is linear and square in throttle, falls linearly
// to none at thrust_speed and adds thrust_roll and thrust_pitch per m/s^2;
// propwash is the airspeed^2 it adds over the surfaces. Lags are in seconds.
#define WING_AIRFRAME(P)                                         \
  P(lift_slope) P(lift_zero) P(stall_angle)                      \
  P(drag_zero) P(drag_induced) P(side_slip)                      \
  P(roll_damping) P(roll_aileron) P(roll_slip) P(roll_zero)      \
  P(pitch_damping) P(pitch_elevator) P(pitch_lift) P(pitch_zero) \
  P(yaw_damping) P(yaw_slip) P(yaw_aileron) P(yaw_rudder)        \
  P(thrust_linear) P(thrust_square) P(thrust_speed)              \
  P(thrust_roll) P(thrust_pitch) P(propwash)                     \
  P(servo_lag) P(motor_lag)

struct wing_airframe_t {
  WING_AIRFRAME(AIRFRAME_MEMBER)
};

#define WING_PARAMETER(name) {#name, &wing_airframe_t::name},
static constexpr airframe_parameter_t<wing_airframe_t> wing_parameters[] = {WING_AIRFRAME(WING_PARAMETER)};
#define MULTIROTOR_PARAMETER(name) {#name, &multirotor_airframe_t::name},
static constexpr airframe_parameter_t<multirotor_airframe_t> multirotor_parameters[] = {MULTIROTOR_AIRFRAME(MULTIROTOR_PARAMETER)};

struct wing_t : rigid_body_t {
  wing_airframe_t airframe;

  double surface[3] = {}; // lagged aileron, elevator and rudder
  double motor = 0;       // lagged throttle
  double airspeed = 0;    // m/s
  double impact_speed = 0; // m/s down at the hardest ground contact

  explicit wing_t(const wing_airframe_t &config) : airframe(config) {}

  // Throttle 0-1, negative is off; aileron, elevator and rudder -1..1.
  void step(float throttle, const double controls[3]);
  // Carried by a hand with this earth acceleration and these body rates.
  void step_held(const double hand_acceleration[3], const double rates[3], float throttle, const double controls[3]);

private:
  void update_actuators(float throttle, const double controls[3]);
};
