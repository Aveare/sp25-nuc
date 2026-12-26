#ifndef AUTOAIM_USBCDC_CONTROL_STRATEGY_HPP
#define AUTOAIM_USBCDC_CONTROL_STRATEGY_HPP

#include <cmath>

enum class CtrlPolicy
{
  Idle,
  PitchOnly,
  SmallYawTrack
};

struct CtrlInputs
{
  bool have_target = false;
  bool plan_control = false;
  int armor_count = 0;
  int aim_id = -1;
  int last_aim_id = -1;
  double yaw_err = 0;
  double pitch_err = 0;
  double yaw_rate = 0;
  bool jumped = false;
};

struct CtrlDecision
{
  CtrlPolicy policy = CtrlPolicy::Idle;
  bool move_yaw = false;
  bool move_pitch = false;
  const char * name = "IDLE";
};

class ControlStrategy
{
public:
  CtrlDecision decide(const CtrlInputs & in)
  {
    CtrlDecision out;
    if (!in.have_target || !in.plan_control) {
      last_ = CtrlPolicy::Idle;
      stable_count_ = 0;
      out.policy = CtrlPolicy::Idle;
      out.name = "IDLE";
      return out;
    }

    // With a live target the gun must keep following the current target box.
    // Pitch-only hold would leave the impact point behind the box.
    last_ = CtrlPolicy::SmallYawTrack;
    stable_count_ = 0;
    out.policy = CtrlPolicy::SmallYawTrack;
    out.move_yaw = true;
    out.move_pitch = true;
    out.name = "FOLLOW_BOX";
    return out;
  }

  void reset()
  {
    last_ = CtrlPolicy::Idle;
    stable_count_ = 0;
  }

private:
  CtrlPolicy last_ = CtrlPolicy::Idle;
  int stable_count_ = 0;
};

#endif
