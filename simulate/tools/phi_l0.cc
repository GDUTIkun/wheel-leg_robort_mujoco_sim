#include "phi_l0.h"

#include <cmath>

namespace wheel_leg {
namespace {

constexpr double kL1 = 0.18;
constexpr double kL2 = 0.225;
constexpr double kPi = 3.14159265358979323846;

}  // namespace

PhiL0Output ComputePhiL0(double theta1, double theta2) {
  const double theta_l2 = theta1 + theta2 - kPi;
  const double x =
      kL1 * std::cos(theta1) + kL2 * std::cos(theta_l2);
  const double y_clockwise =
      kL1 * std::sin(theta1) + kL2 * std::sin(theta_l2);

  PhiL0Output output;
  output.leg_length = std::sqrt(x * x + y_clockwise * y_clockwise);
  output.phi = std::atan2(y_clockwise, x);
  return output;
}

}  // namespace wheel_leg
