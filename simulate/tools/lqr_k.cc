#include "lqr_k.h"

#include <cmath>

namespace wheel_leg {
namespace {

std::array<double, 2> MultiplyNegativeGainByError(const LqrGain& gain,
                                                  const LqrVector& target,
                                                  const LqrVector& states) {
  std::array<double, 2> output = {};
  for (int row = 0; row < 2; ++row) {
    for (int column = 0; column < 6; ++column) {
      output[row] -= gain[row][column] * (states[column] - target[column]);
    }
  }
  return output;
}

}  // namespace

LqrGain LqrK(double leg_length) {
  const double l2 = leg_length * leg_length;
  const double l3 = l2 * leg_length;

  const double mt1 = leg_length * (-2.39157969623688e+1) +
                     l2 * 6.874329080607408 -
                     l3 * 6.793074773604743 -
                     4.620378869870812e-1;
  const double mt2 = leg_length * 2.383150891587195e-1 -
                     l2 * 5.541953848475806e-1 +
                     l3 * 5.114132117579511e-1 -
                     5.470258976643251e-2;
  const double mt3 = leg_length * (-3.124632215887819) -
                     l2 * 2.040923097990466 +
                     l3 * 2.237090999662445 +
                     8.248904219472997e-2;
  const double mt4 = leg_length * 8.403136206110589e-4 -
                     l2 * 6.017589513833972e-4 -
                     l3 * 3.099673798287618e-4 -
                     5.791979264799027e-4;
  const double mt5 = leg_length * (-2.279327519743445) -
                     l2 * 9.697326731786123e-1 +
                     l3 * 9.440661390850392e-1 +
                     8.337127598752862e-2;
  const double mt6 = leg_length * (-2.464881728382248e-1) +
                     l2 * 6.295000742399733e-1 -
                     l3 * 6.198962592730969e-1 +
                     4.76606177482027e-2;
  const double mt7 = leg_length * (-4.402402312384776) -
                     l2 * 1.76060384824052 +
                     l3 * 1.762116592454546 +
                     1.314187456857205e-1;
  const double mt8 = leg_length * (-2.972165549057238e-1) +
                     l2 * 7.42213193925367e-1 -
                     l3 * 7.201240081724961e-1 +
                     5.936403324620259e-2;
  const double mt9 = leg_length * (-1.447699201922544e+1) +
                     l2 * 3.864374282566105e+1 -
                     l3 * 3.910830423181102e+1 +
                     2.625682894411074;
  const double mt10 = leg_length * 5.242907182061521e-2 -
                      l2 * 1.607855312916611e-1 +
                      l3 * 1.744715842186352e-1 +
                      4.08369913664988;
  const double mt11 = leg_length * (-6.56972028731202) +
                      l2 * 1.754577670839227e+1 -
                      l3 * 1.776245618310713e+1 +
                      1.202461364965404;
  const double mt12 = leg_length * 1.694233836047362e-2 -
                      l2 * 5.127137784696287e-2 +
                      l3 * 5.514761988950379e-2 +
                      1.867964554092337;

  return {{
      {{mt1, mt3, mt5, mt7, mt9, mt11}},
      {{mt2, mt4, mt6, mt8, mt10, mt12}},
  }};
}

LqrTorqueOutput CalcLqrTorque(double leg_length, const LqrVector& target,
                              const LqrVector& states) {
  const std::array<double, 2> torque =
      MultiplyNegativeGainByError(LqrK(leg_length), target, states);

  LqrTorqueOutput output = {};
  output.fly_flag = false;
  output.wheel_torque = torque[0];
  output.hip_torque = torque[1];
  output.torque_magnitude =
      std::hypot(output.wheel_torque, output.hip_torque);
  return output;
}

}  // namespace wheel_leg
