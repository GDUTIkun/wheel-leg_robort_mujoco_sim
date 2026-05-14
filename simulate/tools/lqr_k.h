#ifndef WHEEL_LEG_SIMULATE_TOOLS_LQR_K_H_
#define WHEEL_LEG_SIMULATE_TOOLS_LQR_K_H_

#include <array>

namespace wheel_leg {

using LqrGain = std::array<std::array<double, 6>, 2>;

enum class LqrJumpState {
  kNormal,
  kRetractLeg,
};

struct LqrLegState {
  double leg_length;
  double normal_force;
  double theta;
  double theta_rate;
  LqrJumpState jump_state = LqrJumpState::kNormal;
};

struct LqrChassisState {
  double distance;
  double velocity;
  double pitch;
  double pitch_rate;
};

struct LqrTarget {
  double distance;
  double velocity;
};

struct LqrTorqueOutput {
  double wheel_torque;
  double hip_torque;
  double torque_magnitude;
  bool fly_flag;
};

// C++ version of simulate/matlab_function/LQR_K.m.
// Output order matches MATLAB reshape(..., 2, 6): K[row][column].
LqrGain LqrK(double leg_length);

// Calculates wheel and hip torque from the LQR gain and current state.
// In flight, wheel torque is zero and hip torque only keeps theta/theta_rate
// feedback so the leg tends toward vertical.
LqrTorqueOutput CalcLqrTorque(const LqrLegState& leg,
                              const LqrChassisState& chassis,
                              const LqrTarget& target);

}  // namespace wheel_leg

#endif  // WHEEL_LEG_SIMULATE_TOOLS_LQR_K_H_
