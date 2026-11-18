#include "trapezoid.h"

TrapezoidTrajectory::TrapezoidTrajectory()
  : target_pos(0.0f),
    curr_pos(0.0f),
    curr_vel(0.0f),
    vel_max(5.0f),
    acc_max(10.0f),
    is_done(true) {
}

void TrapezoidTrajectory::init(float initial_pos, float v_max, float a_max) {
  curr_pos = initial_pos;
  target_pos = initial_pos;
  curr_vel = 0.0f;
  setLimits(v_max, a_max);
  is_done = true;
}

void TrapezoidTrajectory::setTarget(float pos) {
  target_pos = pos;
  is_done = false;
}

void TrapezoidTrajectory::setLimits(float v_max, float a_max) {
  vel_max = (v_max > 0.01f) ? v_max : 0.01f;
  acc_max = (a_max > 0.01f) ? a_max : 0.01f;
}

void TrapezoidTrajectory::reset(float pos, float vel) {
  curr_pos = pos;
  target_pos = pos;
  curr_vel = vel;
  is_done = true;
}

void TrapezoidTrajectory::update(float dt) {
  if (dt <= 0.0f || dt > 0.1f) return;

  float diff = target_pos - curr_pos;
  float abs_diff = fabsf(diff);

  // Check if target reached
  if (abs_diff < 0.001f && fabsf(curr_vel) < (acc_max * dt * 1.5f)) {
    curr_pos = target_pos;
    curr_vel = 0.0f;
    is_done = true;
    return;
  }

  is_done = false;
  float sgn = (diff >= 0.0f) ? 1.0f : -1.0f;

  // Maximum allowed speed to brake in distance abs_diff: v^2 = 2 * a * d
  float v_allowed = sqrtf(2.0f * acc_max * abs_diff);
  float v_target = (v_allowed < vel_max) ? v_allowed : vel_max;
  v_target *= sgn;

  // Accelerate / decelerate towards v_target with acceleration acc_max
  float delta_v = v_target - curr_vel;
  float max_delta_v = acc_max * dt;

  if (delta_v > max_delta_v) {
    curr_vel += max_delta_v;
  } else if (delta_v < -max_delta_v) {
    curr_vel -= max_delta_v;
  } else {
    curr_vel = v_target;
  }

  curr_pos += curr_vel * dt;
}
