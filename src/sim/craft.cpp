#include "sim/craft.h"

#include <math.h>

void rigid_body_t::set_attitude(double roll, double pitch, double yaw) {
  const double cr = cos(roll / 2), sr = sin(roll / 2);
  const double cp = cos(pitch / 2), sp = sin(pitch / 2);
  const double cy = cos(yaw / 2), sy = sin(yaw / 2);
  q[0] = cr * cp * cy + sr * sp * sy;
  q[1] = sr * cp * cy - cr * sp * sy;
  q[2] = cr * sp * cy + sr * cp * sy;
  q[3] = cr * cp * sy - sr * sp * cy;
  update_rotation();
}

void rigid_body_t::update_rotation() {
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  rotation[0][0] = 1 - 2 * (y * y + z * z);
  rotation[0][1] = 2 * (x * y - w * z);
  rotation[0][2] = 2 * (x * z + w * y);
  rotation[1][0] = 2 * (x * y + w * z);
  rotation[1][1] = 1 - 2 * (x * x + z * z);
  rotation[1][2] = 2 * (y * z - w * x);
  rotation[2][0] = 2 * (x * z - w * y);
  rotation[2][1] = 2 * (y * z + w * x);
  rotation[2][2] = 1 - 2 * (x * x + y * y);
}

void rigid_body_t::integrate_attitude() {
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  q[0] += 0.5 * SIM_DT * (-x * omega[0] - y * omega[1] - z * omega[2]);
  q[1] += 0.5 * SIM_DT * (w * omega[0] + y * omega[2] - z * omega[1]);
  q[2] += 0.5 * SIM_DT * (w * omega[1] + z * omega[0] - x * omega[2]);
  q[3] += 0.5 * SIM_DT * (w * omega[2] + x * omega[1] - y * omega[0]);
  const double norm = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  for (double &component : q) component /= norm;
  update_rotation();
}

void rigid_body_t::integrate_position() {
  for (unsigned i = 0; i < 3; i++) {
    velocity[i] += acceleration[i] * SIM_DT;
    position[i] += velocity[i] * SIM_DT;
  }
}

double rigid_body_t::heading() const {
  return atan2(rotation[1][0], rotation[0][0]);
}

void rigid_body_t::imu_sample(vec3_t &gyro, vec3_t &accel) const {
  double force[3] = {};
  for (unsigned body = 0; body < 3; body++) {
    for (unsigned earth = 0; earth < 3; earth++) {
      force[body] += rotation[earth][body] * (acceleration[earth] - (earth == 2 ? SIM_GRAVITY : 0));
    }
  }
  gyro = {{float(omega[0]), float(-omega[1]), float(omega[2])}};
  const double scale = accel_scale / SIM_GRAVITY;
  accel = {{float(-force[1] * scale), float(-force[0] * scale), float(-force[2] * scale)}};
}

// A slope rolls a resting vehicle onto it, keeping its heading.
void multirotor_t::rest_on_slope() {
  const double yaw = atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
  const double cy = cos(yaw / 2), sy = sin(yaw / 2), cr = cos(ground_tilt / 2), sr = sin(ground_tilt / 2);
  q[0] = cy * cr;
  q[1] = cy * sr;
  q[2] = sy * sr;
  q[3] = sy * cr;
  update_rotation();
}

void multirotor_t::step(const float motors[4]) {
  const multirotor_airframe_t &a = airframe;
  const double inertia[3] = {a.inertia_roll, a.inertia_pitch, a.inertia_yaw};
  double thrust[4];
  for (unsigned i = 0; i < 4; i++) {
    const double command = motors[i] < 0 ? 0 : double(motors[i]);
    speed[i] += (1 - exp(-SIM_DT / a.motor_lag)) * (command - speed[i]);
    thrust[i] = a.max_thrust * speed[i] * speed[i];
  }
  // Physical positions BL, FL, BR, FR; alternating reaction torque signs.
  const double torque[3] = {
      a.arm * (thrust[0] + thrust[1] - thrust[2] - thrust[3]),
      a.arm * (-thrust[0] + thrust[1] - thrust[2] + thrust[3]),
      a.reaction_torque * (thrust[0] - thrust[1] - thrust[2] + thrust[3]),
  };
  double derivative[3];
  for (unsigned i = 0; i < 3; i++) {
    const unsigned j = (i + 1) % 3, k = (i + 2) % 3;
    derivative[i] = (torque[i] - (inertia[k] - inertia[j]) * omega[j] * omega[k] - a.rotational_damping * omega[i]) / inertia[i];
  }
  for (unsigned i = 0; i < 3; i++) omega[i] += derivative[i] * SIM_DT;
  integrate_attitude();

  const double total = thrust[0] + thrust[1] + thrust[2] + thrust[3];
  for (unsigned i = 0; i < 3; i++) {
    acceleration[i] = -rotation[i][2] * total / a.mass - a.drag * (velocity[i] - wind[i]);
    if (i == 2) acceleration[i] += SIM_GRAVITY;
  }
  if (position[2] >= 0 && velocity[2] > 0) {
    acceleration[2] = -fmin(velocity[2] / SIM_DT, 3 * SIM_GRAVITY);
  } else if (position[2] >= 0 && velocity[2] >= -1e-9 && acceleration[2] >= 0) {
    for (unsigned i = 0; i < 3; i++) acceleration[i] = velocity[i] = omega[i] = 0;
    if (ground_tilt != 0) rest_on_slope();
  }
  integrate_position();
}

void wing_t::update_actuators(float throttle, const double controls[3]) {
  const double command = throttle < 0 ? 0 : fmin(double(throttle), 1);
  motor += (1 - exp(-SIM_DT / airframe.motor_lag)) * (command - motor);
  for (unsigned i = 0; i < 3; i++)
    surface[i] += (1 - exp(-SIM_DT / airframe.servo_lag)) * (fmax(-1, fmin(1, controls[i])) - surface[i]);
}

void wing_t::step(float throttle, const double controls[3]) {
  const wing_airframe_t &a = airframe;
  update_actuators(throttle, controls);
  const double aileron = surface[0], elevator = surface[1], rudder = surface[2];

  double air[3] = {};
  for (unsigned body = 0; body < 3; body++) {
    for (unsigned earth = 0; earth < 3; earth++)
      air[body] += rotation[earth][body] * (velocity[earth] - wind[earth]);
  }
  airspeed = sqrt(air[0] * air[0] + air[1] * air[1] + air[2] * air[2]);
  const double angle_of_attack = airspeed > 0.1 ? atan2(air[2], air[0]) : 0;
  const double sideslip = airspeed > 0.1 ? asin(fmax(-1, fmin(1, air[1] / airspeed))) : 0;
  const double v2 = airspeed * airspeed;

  // Attached flow blends into a flat plate's past the stall, either way up.
  const double sa = sin(angle_of_attack), ca = cos(angle_of_attack);
  const double stalled = 1 / (1 + exp(-40 * (fabs(angle_of_attack) - a.stall_angle)));
  const double attached = a.lift_zero + a.lift_slope * angle_of_attack;
  const double plate = a.lift_slope / M_PI; // sin^2 plate force with twice this lift
  const double lift = (1 - stalled) * attached + stalled * 2 * plate * sa * fabs(sa) * ca;
  const double drag = a.drag_zero + (1 - stalled) * a.drag_induced * attached * attached + stalled * 2 * plate * fabs(sa * sa * sa);

  const double static_thrust = a.thrust_linear * motor + a.thrust_square * motor * motor;
  const double thrust = static_thrust * fmax(0, 1 - fmax(0, air[0]) / a.thrust_speed);

  const double force[3] = {
      thrust + v2 * (lift * sa - drag * ca),
      v2 * a.side_slip * sideslip,
      v2 * (-lift * ca - drag * sa),
  };

  // Surfaces lose their grip with the flow over them.
  const double surface_v2 = (1 - 0.5 * stalled) * v2 + a.propwash * thrust;
  const double damping_speed = sqrt(v2 + a.propwash * thrust);
  const double derivative[3] = {
      damping_speed * a.roll_damping * omega[0] + surface_v2 * a.roll_aileron * aileron + v2 * (a.roll_slip * sideslip + a.roll_zero) + a.thrust_roll * thrust,
      damping_speed * a.pitch_damping * omega[1] + surface_v2 * a.pitch_elevator * elevator + v2 * (a.pitch_lift * lift + a.pitch_zero) + a.thrust_pitch * thrust,
      airspeed * a.yaw_damping * omega[2] + v2 * (a.yaw_slip * sideslip + a.yaw_aileron * aileron) + surface_v2 * a.yaw_rudder * rudder,
  };
  for (unsigned i = 0; i < 3; i++) omega[i] += derivative[i] * SIM_DT;
  integrate_attitude();

  for (unsigned i = 0; i < 3; i++) {
    acceleration[i] = i == 2 ? SIM_GRAVITY : 0;
    for (unsigned body = 0; body < 3; body++) acceleration[i] += rotation[i][body] * force[body];
  }
  // The belly stops on flat ground and slides to rest.
  if (position[2] >= 0 && velocity[2] > 0) {
    impact_speed = fmax(impact_speed, velocity[2]);
    acceleration[2] = -fmin(velocity[2] / SIM_DT, 10 * SIM_GRAVITY);
    for (unsigned i = 0; i < 2; i++) acceleration[i] = -velocity[i] * 2;
    for (double &rate : omega) rate *= 1 - SIM_DT / 0.05;
  }
  integrate_position();
}

void wing_t::step_held(const double hand_acceleration[3], const double rates[3], float throttle, const double controls[3]) {
  update_actuators(throttle, controls);
  for (unsigned i = 0; i < 3; i++) {
    omega[i] = rates[i];
    acceleration[i] = hand_acceleration[i];
  }
  integrate_attitude();
  integrate_position();
}
