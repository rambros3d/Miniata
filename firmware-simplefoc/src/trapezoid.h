#ifndef __MINIATA_TRAPEZOID_H__
#define __MINIATA_TRAPEZOID_H__

#include <Arduino.h>
#include <math.h>

class TrapezoidTrajectory {
public:
  TrapezoidTrajectory();

  void init(float initial_pos, float v_max = 5.0f, float a_max = 10.0f);
  void setTarget(float pos);
  void setLimits(float v_max, float a_max);
  void reset(float pos, float vel = 0.0f);

  // Advance trajectory by dt seconds
  void update(float dt);

  float getPosition() const { return curr_pos; }
  float getVelocity() const { return curr_vel; }
  float getTarget() const { return target_pos; }
  bool  isDone() const { return is_done; }

private:
  float target_pos;
  float curr_pos;
  float curr_vel;
  float vel_max;
  float acc_max;
  bool  is_done;
};

#endif // __MINIATA_TRAPEZOID_H__
