#ifndef WHEEL_LEG_SIMULATE_TOOLS_PHI_L0_H_
#define WHEEL_LEG_SIMULATE_TOOLS_PHI_L0_H_

namespace wheel_leg {

struct PhiL0Output {
  double leg_length;
  double phi;
};

// C++ version of simulate/matlab_function/phi_L0.m.
// Output order matches the MATLAB function:
// [L0, phi].
PhiL0Output ComputePhiL0(double theta1, double theta2);

}  // namespace wheel_leg

#endif  // WHEEL_LEG_SIMULATE_TOOLS_PHI_L0_H_
