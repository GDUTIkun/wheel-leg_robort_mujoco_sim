#include "vmc.h"

#include <cmath>

namespace wheel_leg {

VmcOutput SerialVMC(double force, double torque, double leg_length,
                    double phi, double theta1, double theta2) {
  const double t2 = std::cos(phi);
  const double t3 = std::cos(theta1);
  const double t4 = std::sin(phi);
  const double t5 = std::sin(theta1);
  const double t6 = 1.0 / leg_length;
  const double t7 = -theta2;
  const double t8 = t7 + theta1;
  const double t11 = t3 * (9.0 / 5.0e+1);
  const double t12 = t5 * (9.0 / 5.0e+1);
  const double t9 = std::cos(t8);
  const double t10 = std::sin(t8);
  const double t13 = -t11;
  const double t14 = -t12;
  const double t15 = t9 * (9.0 / 4.0e+1);
  const double t16 = t10 * (9.0 / 4.0e+1);
  const double t17 = t13 + t15;
  const double t18 = t14 + t16;

  VmcOutput output;
  output.joint1_torque =
      force * (t2 * t18 + t4 * t17) - torque * t6 * (t2 * t17 + t4 * t18);
  output.joint2_torque =
      -force * (t2 * t16 + t4 * t15) + torque * t6 * (t2 * t15 + t4 * t16);
  return output;
}

}  // namespace wheel_leg
