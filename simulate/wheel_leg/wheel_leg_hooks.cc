#include "wheel_leg_hooks.h"
#include "sensor.h"
#include "vmc.h"
#include "phi_l0.h"
#include "pid.h"

#include <iostream>

namespace wheel_leg {
namespace {

constexpr double kPi = 3.14159265358979323846;

PIDInstance leglen_pid_l;
PIDInstance phi_pid_l;
bool pid_initialized = false;

PID_Init_Config_s leg_length_pid_conf = {
    .Kp = 4000,
    .Kd = 200,
    .Ki = 500,
    .MaxOut = 60,
    .DeadBand = 0.0001f,
    .Improve = PID_ChangingIntegrationRate | PID_Trapezoid_Intergral |
               PID_DerivativeFilter | PID_Derivative_On_Measurement,
    .IntegralLimit = 20,
    .CoefA = 0.005,
    .CoefB = 0.01,
    .Output_LPF_RC = 0.0f,
    .Derivative_LPF_RC = 0.01,
};

PID_Init_Config_s phi_pid_conf = {
    .Kp = 4000,
    .Kd = 200,
    .Ki = 500,
    .MaxOut = 60,
    .DeadBand = 0.0001f,
    .Improve = PID_ChangingIntegrationRate | PID_Trapezoid_Intergral |
               PID_DerivativeFilter | PID_Derivative_On_Measurement,
    .IntegralLimit = 20,
    .CoefA = 0.005,
    .CoefB = 0.01,
    .Output_LPF_RC = 0.0f,
    .Derivative_LPF_RC = 0.01,
};

double RadiansToDegrees(double radians) {
  return radians * 180.0 / kPi;
}

}  // namespace


void OnModelLoaded(mjModel* m, mjData* d) {
  std::cout << "wheel_leg simulate ready: nq=" << m->nq << ", nv=" << m->nv
            << ", nu=" << m->nu << std::endl;

  // Let the official simulate UI sliders start from zero torque.
  for (int i = 0; i < m->nu; ++i) {
    d->ctrl[i] = 0.0;
  }

  PIDInit(&leglen_pid_l, &leg_length_pid_conf);
  PIDInit(&phi_pid_l, &phi_pid_conf);
  pid_initialized = true;

  std::cout << "Open the right-side Control panel in simulate UI and drag the"
            << " actuator sliders to change torque." << std::endl;
}

void BeforeStep(mjModel* m, mjData* d) {
  // Leave d->ctrl untouched here so the built-in simulate UI sliders
  // can directly control actuator torque values.
  if (!pid_initialized) {
    return;
  }

  (void)m;
  (void)d;
}

void AfterStep(const mjModel* m, const mjData* d) {
  static int step_count = 0;
  if (step_count % 120 == 0) {
    
    // PrintSensors(m, d)
  double theta1 = GetAbsoluteJointAngle(m, d, "right_hip_joint");
  double theta2 = GetAbsoluteJointAngle(m, d, "right_calf_joint");
  PhiL0Output right_leg_phi_l0 = ComputePhiL0(theta1, theta2);

  std::cout << "right_leg_phi_l0: " << right_leg_phi_l0.leg_length << ", " << RadiansToDegrees(right_leg_phi_l0.phi)
            << std::endl; 
  }
  ++step_count;
}

}  // namespace wheel_leg
