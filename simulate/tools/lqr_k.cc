#include "lqr_k.h"

#include <cmath>

namespace wheel_leg {
namespace {

constexpr double kMinGroundNormalForce = 20.0;

double StateFeedbackTorque(const std::array<double, 6>& gain,
                           const LqrLegState& leg,
                           const LqrChassisState& chassis,
                           const LqrTarget& target,
                           bool include_chassis_feedback) {
  double torque = gain[0] * -leg.theta + gain[1] * -leg.theta_rate;

  if (include_chassis_feedback) {
    torque += gain[2] * (target.distance - chassis.distance) +
              gain[3] * (target.velocity - chassis.velocity) +
              gain[4] * -chassis.pitch + gain[5] * -chassis.pitch_rate;
  }

  return torque;
}

}  // namespace

LqrGain LqrK(double leg_length) {
  const double l2 = leg_length * leg_length;
  const double l3 = l2 * leg_length;

  const double mt1 = leg_length * (-2.219352553961029e+1) +
                     l2 * 9.827678394218493e-1 -
                     l3 * 2.192354273782143e-1 -
                     6.18863348546581e-1;
  const double mt2 = leg_length * 9.404509153592222e-2 -
                     l2 * 9.375372538663571e-2 +
                     l3 * 3.220380165184313e-2 -
                     4.078678264222716e-2;
  const double mt3 = leg_length * (-3.705393872029474) -
                     l2 * 8.635284777788631e-2 +
                     l3 * 8.962373129542416e-2 +
                     1.361292522640216e-1;
  const double mt4 = leg_length * 7.201059544732135e-4 -
                     l2 * 6.463709105902907e-4 +
                     l3 * 2.108613309261857e-4 -
                     5.574255886630379e-4;
  const double mt5 = leg_length * (-2.53186868653471) -
                     l2 * 1.381161251388318e-1 +
                     l3 * 4.942047816697125e-2 +
                     1.071351461905792e-1;
  const double mt6 = leg_length * (-8.159795486922305e-2) +
                     l2 * 8.324881565612624e-2 -
                     l3 * 2.897190439722091e-2 +
                     3.222654728605316e-2;
  const double mt7 = leg_length * (-4.866860024608232) -
                     l2 * 2.16098700072538e-1 +
                     l3 * 8.438440133403664e-2 +
                     1.747665666081938e-1;
  const double mt8 = leg_length * (-1.030467320020517e-1) +
                     l2 * 1.044959396814424e-1 -
                     l3 * 3.624030603025406e-2 +
                     4.105941500324729e-2;
  const double mt9 = leg_length * (-4.326856859523712) +
                     l2 * 4.481304276385164 -
                     l3 * 1.572670820715055 +
                     1.688247668315863;
  const double mt10 = leg_length * 9.656792145416603e-3 -
                      l2 * 1.115433805041145e-2 +
                      l3 * 4.130993999683816e-3 +
                      4.087514306524093;
  const double mt11 = leg_length * (-1.961003260489242) +
                      l2 * 2.03124655982052 -
                      l3 * 7.129310170706407e-1 +
                      7.768830504062311e-1;
  const double mt12 = leg_length * 3.280199643112953e-3 -
                      l2 * 3.773916509200733e-3 +
                      l3 * 1.394234225869775e-3 +
                      1.869189917870872;

  return {{
      {{mt1, mt3, mt5, mt7, mt9, mt11}},
      {{mt2, mt4, mt6, mt8, mt10, mt12}},
  }};
}

LqrTorqueOutput CalcLqrTorque(const LqrLegState& leg,
                              const LqrChassisState& chassis,
                              const LqrTarget& target) {
  const bool fly_flag =
      leg.normal_force < kMinGroundNormalForce ||
      leg.jump_state == LqrJumpState::kRetractLeg;
  const LqrGain gain = LqrK(leg.leg_length);

  LqrTorqueOutput output = {};
  output.fly_flag = fly_flag;
  output.wheel_torque =
      fly_flag ? 0.0 : StateFeedbackTorque(gain[0], leg, chassis, target, true);
  output.hip_torque =
      StateFeedbackTorque(gain[1], leg, chassis, target, !fly_flag);
  output.torque_magnitude =
      std::hypot(output.wheel_torque, output.hip_torque);
  return output;
}

}  // namespace wheel_leg
