#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rm_chassis_controllers
{
struct JumpSwitch
{
  bool active{}, armed{}, flew{}, preparing{};
  double prepare_start{}, ready_since{ -1.0 };
  double start{}, stable_since{ -1.0 }, air_since{ -1.0 };

  bool update(double now, bool pressed, bool supported, bool airborne, bool stable, bool auto_prepare = false,
              bool can_prepare = false)
  {
    const bool trigger = armed && pressed;
    armed = !pressed;
    if (!active)
    {
      if (auto_prepare)
      {
        if (trigger && !preparing && can_prepare && supported)
        {
          preparing = true;
          prepare_start = now;
          ready_since = -1.0;
        }
        if (!preparing)
          return false;
        if (now - prepare_start > 2.0 || now < prepare_start)
        {
          preparing = false;
          return false;
        }
        if (!supported || !stable)
          ready_since = -1.0;
        else if (ready_since < 0.0)
          ready_since = now;
        if (ready_since < 0.0 || now - ready_since < 0.10)
          return false;
        preparing = false;
      }
      else if (!trigger || !supported || !stable)
      {
        return false;
      }
      active = true;
      start = now;
      flew = false;
      air_since = stable_since = -1.0;
      return true;
    }
    if (now < start)
      throw std::runtime_error("Jump clock moved backwards");
    if (airborne)
    {
      if (air_since < 0.0)
        air_since = now;
      flew |= now - air_since >= 0.02;
    }
    else
    {
      air_since = -1.0;
    }
    if (!supported || !stable)
      stable_since = -1.0;
    else if (stable_since < 0.0)
      stable_since = now;
    // A failed takeoff also exits once the robot is standing safely.
    if (now - start >= 1.2 && stable_since >= 0.0 && now - stable_since >= 0.10)
    {
      active = false;
      armed = false;
      return true;
    }
    return false;
  }
};

inline double jumpTorqueLimit(double speed, double torque, double stall, double free_speed, double power)
{
  if (free_speed > 0.0 && speed * torque > 0.0)
    stall *= std::max(0.0, 1.0 - std::abs(speed) / free_speed);
  if (power > 0.0 && std::abs(speed) > 1.0e-6)
    stall = std::min(stall, power / std::abs(speed));
  return stall;
}
}  // namespace rm_chassis_controllers
