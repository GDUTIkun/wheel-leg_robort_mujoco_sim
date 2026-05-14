#include "wheel_leg_hooks.h"
#include "simulate.h"
#include "sensor.h"
#include "plotter.h"
#include "vmc.h"
#include "math_utils.h"
#include "pid.h"
#include "actuator.h"
#include "lqr_k.h"

#include <algorithm>
#include <chrono>
#include <iostream>

namespace wheel_leg {
namespace {

constexpr double kDefaultTargetPhiDeg = 90.0;
constexpr double kDefaultTargetLegLength = 0.25;
constexpr double kMinTargetLegLength = 0.14;
constexpr double kMaxTargetLegLength = 0.35;
constexpr double kMaxTargetVelocity = 2.5;
constexpr double kDefaultTurnRate = 3.5;
constexpr double kVelocityDampingPerStep = 0.02;
constexpr double kKeyboardHoldSeconds = 0.15;

// The values below are intentionally easy to tweak after on-robot or in-sim
// testing. Keyboard feel depends heavily on the final controller bandwidth and
// model scaling, so these should be adjusted according to actual control
// response instead of treated as fixed constants.
constexpr double kVelocityStepPerKeypress = 0.03;
constexpr double kLegLengthStepPerKeypress = 0.002;

mujoco::Simulate* g_sim = nullptr;

PIDInstance leglen_pid_l;
PIDInstance phi_pid_l;
PIDInstance leglen_pid_r;
PIDInstance phi_pid_r;
bool pid_initialized = false;

struct KeyboardTargets {
  double target_velocity = 0.0;
  double target_yaw_rate = 0.0;
  double target_distance = 0.0;
  double target_leg_length = kDefaultTargetLegLength;
  double target_phi = DegreesToRadians(kDefaultTargetPhiDeg);
};

KeyboardTargets keyboard_targets;

PID_Init_Config_s leg_length_pid_conf = {
    .Kp = 3500,
    .Ki = 10,
    .Kd = 30,
    .MaxOut = 5000,
    .DeadBand = 0.0001f,
    .Improve = static_cast<PID_Improvement_e>(
        PID_ChangingIntegrationRate | PID_DerivativeFilter | PID_Derivative_On_Measurement),
    .IntegralLimit = 5000,
    .CoefA = 0.05,
    .CoefB = 0.1,
    .Output_LPF_RC = 0.0f,
    .Derivative_LPF_RC = 0.01,
};

PID_Init_Config_s phi_pid_conf = {
    .Kp = 10,
    .Ki = 0.1,
    .Kd = 0.9,
    .MaxOut = 50,
    .DeadBand = 0.0001f,
    .Improve = static_cast<PID_Improvement_e>(
        PID_Trapezoid_Intergral | PID_DerivativeFilter | PID_Derivative_On_Measurement),
    .IntegralLimit = 500,
    .Output_LPF_RC = 0.0f,
    .Derivative_LPF_RC = 0.01,
};

double Clamp(double value, double min_value, double max_value) {
  if (value < min_value) {
    return min_value;
  }
  if (value > max_value) {
    return max_value;
  }
  return value;
}

double SecondsSinceKeyEvent() {
  if (g_sim == nullptr) {
    return 1e9;
  }

  const auto now = mujoco::Simulate::Clock::now();
  const double now_seconds =
      std::chrono::duration<double>(now.time_since_epoch()).count();
  return now_seconds - g_sim->uistate.keytime;
}

int GetActiveKeyboardKey() {
  if (g_sim == nullptr) {
    return 0;
  }
  if (g_sim->uistate.type != mjEVENT_KEY) {
    return 0;
  }
  if (SecondsSinceKeyEvent() > kKeyboardHoldSeconds) {
    return 0;
  }
  return g_sim->uistate.key;
}

void ApplyKeyboardControl(double dt) {
  const int key = GetActiveKeyboardKey();

  switch (key) {
    case 'W':
      // Tune kVelocityStepPerKeypress after testing if forward response feels
      // too weak or too aggressive.
      keyboard_targets.target_velocity += kVelocityStepPerKeypress;
      break;
    case 'S':
      // Tune kVelocityStepPerKeypress after testing if reverse response feels
      // too weak or too aggressive.
      keyboard_targets.target_velocity -= kVelocityStepPerKeypress;
      break;
    case 'A':
      // Tune kDefaultTurnRate after testing once yaw control is connected.
      keyboard_targets.target_yaw_rate = kDefaultTurnRate;
      break;
    case 'D':
      // Tune kDefaultTurnRate after testing once yaw control is connected.
      keyboard_targets.target_yaw_rate = -kDefaultTurnRate;
      break;
    case 'Q':
      // Tune kLegLengthStepPerKeypress in simulation to get a usable leg
      // length adjustment speed without making the chassis bounce.
      keyboard_targets.target_leg_length += kLegLengthStepPerKeypress;
      break;
    case 'E':
      // Tune kLegLengthStepPerKeypress in simulation to get a usable leg
      // length adjustment speed without making the chassis bounce.
      keyboard_targets.target_leg_length -= kLegLengthStepPerKeypress;
      break;
    case 'F':
      keyboard_targets.target_leg_length = kDefaultTargetLegLength;
      break;
    default:
      if (keyboard_targets.target_velocity > 0.0) {
        keyboard_targets.target_velocity =
            std::max(0.0, keyboard_targets.target_velocity -
                              kVelocityDampingPerStep * dt / 0.01);
      } else if (keyboard_targets.target_velocity < 0.0) {
        keyboard_targets.target_velocity =
            std::min(0.0, keyboard_targets.target_velocity +
                              kVelocityDampingPerStep * dt / 0.01);
      }
      keyboard_targets.target_yaw_rate = 0.0;
      break;
  }

  keyboard_targets.target_leg_length = Clamp(
      keyboard_targets.target_leg_length, kMinTargetLegLength,
      kMaxTargetLegLength);
  keyboard_targets.target_velocity = Clamp(
      keyboard_targets.target_velocity, -kMaxTargetVelocity,
      kMaxTargetVelocity);
  keyboard_targets.target_distance += keyboard_targets.target_velocity * dt;
}

LqrVector BuildLqrStates(const LegState& leg,
                         const RobotSensorData& sensor_data) {
  return {{
      leg.kinematics.phi,
      leg.kinematics.phi_rate,
      sensor_data.base_link.distance,
      sensor_data.base_link.velocity,
      sensor_data.base_link.pitch,
      sensor_data.base_link.pitch_rate,
  }};
}

LqrVector BuildLqrTarget(const KeyboardTargets& keyboard_targets) {
  return {{
      DegreesToRadians(90.0),//keyboard_targets.target_phi,
      0.0,
      0.0,//keyboard_targets.target_distance,
      0.0,//keyboard_targets.target_velocity,
      0.0,
      0.0,
  }};
}

}  // namespace

void SetSimulateHandle(mujoco::Simulate* sim) {
  g_sim = sim;
  SetPlotSimulateHandle(sim);
}

void OnModelLoaded(mjModel* m, mjData* d) {
  std::cout << "wheel_leg simulate ready: nq=" << m->nq << ", nv=" << m->nv
            << ", nu=" << m->nu << std::endl;

  // Let the official simulate UI sliders start from zero torque.
  for (int i = 0; i < m->nu; ++i) {
    d->ctrl[i] = 0.0;
  }

  //Init
  PIDInit(&leglen_pid_l, &leg_length_pid_conf);
  PIDInit(&phi_pid_l, &phi_pid_conf);
  PIDInit(&leglen_pid_r, &leg_length_pid_conf);
  PIDInit(&phi_pid_r, &phi_pid_conf);
  pid_initialized = true;
  keyboard_targets = KeyboardTargets();
  ResetPlots();

  std::cout << "Open the right-side Control panel in simulate UI and drag the"
            << " actuator sliders to change torque." << std::endl;
  std::cout << "Keyboard: W/S speed target, A/D yaw-rate target, Q/E leg "
            << "length, F reset leg length." << std::endl;
}

void BeforeStep(mjModel* m, mjData* d) {
  static int step_count = 0;
  // Leave d->ctrl untouched here so the built-in simulate UI sliders
  // can directly control actuator torque values.
  if (!pid_initialized) {
    return;
  }
  ApplyKeyboardControl(m->opt.timestep);
  const RobotSensorData sensor_data = AssembleSensorData(m, d);
  const LegKinematics& right_leg = sensor_data.right_leg.kinematics;
  const LegKinematics& left_leg = sensor_data.left_leg.kinematics;
  // const double target_phi = keyboard_targets.target_phi;
  // const double target_leg_length = keyboard_targets.target_leg_length;
  const double target_phi = DegreesToRadians(90.0);
  const double target_leg_length = 0.25;

  // float u_phi_r = PIDCalculate(&phi_pid_r, right_leg.phi, target_phi);
  float u_leg_length_r = PIDCalculate(&leglen_pid_r, right_leg.leg_length,
                                     target_leg_length);
  // float u_phi_l = PIDCalculate(&phi_pid_l, left_leg.phi, target_phi);
  float u_leg_length_l = PIDCalculate(&leglen_pid_l, left_leg.leg_length,
                                     target_leg_length); 

  const LqrVector lqr_target = BuildLqrTarget(keyboard_targets);
  const LqrVector lqr_states_l = BuildLqrStates(sensor_data.left_leg,
                                                sensor_data);
  const LqrVector lqr_states_r = BuildLqrStates(sensor_data.right_leg,
                                                sensor_data);
  LqrTorqueOutput LQR_L =
      CalcLqrTorque(left_leg.leg_length, lqr_target, lqr_states_l);
  LqrTorqueOutput LQR_R =
      CalcLqrTorque(right_leg.leg_length, lqr_target, lqr_states_r);
 
  VmcOutput T_r =  SerialVMC(-u_leg_length_r, -LQR_R.hip_torque, right_leg.leg_length,
                           right_leg.phi, right_leg.hip_absolute,
                           right_leg.calf_absolute);
  VmcOutput T_l =  SerialVMC(-u_leg_length_l, -LQR_L.hip_torque, left_leg.leg_length,
                           left_leg.phi, left_leg.hip_absolute,
                           left_leg.calf_absolute);
  
  Set_Val(m, d, "right_hip_motor", T_r.joint1_torque);
  Set_Val(m, d, "right_knee_motor", T_r.joint2_torque);
  Set_Val(m, d, "left_hip_motor", T_l.joint1_torque);
  Set_Val(m, d, "left_knee_motor", T_l.joint2_torque);
  const double right_wheel_torque = LQR_R.wheel_torque;
  const double left_wheel_torque = LQR_L.wheel_torque;
  Set_Val(m, d, "right_wheel_motor", right_wheel_torque);
  Set_Val(m, d, "left_wheel_motor", left_wheel_torque);

  // PlotLines("phi", "Phi Tracking", "%.1f deg",
  //           {{"target", RadiansToDegrees(target_phi)},
  //            {"current", RadiansToDegrees(right_leg.phi)}});

  // PlotLines("leg_length", "Leg Length Tracking", "%.3f m",
  //           {{"target", target_leg_length},
  //            {"current", right_leg.leg_length}});
  // PlotLines("keyboard_targets", "Keyboard Targets", "%.3f",
  //           {{"target_v", keyboard_targets.target_velocity},
  //            {"target_wz", keyboard_targets.target_yaw_rate},
  //            {"target_len", keyboard_targets.target_leg_length}});


  if (step_count % 120 == 0) {
    std::cout << RadiansToDegrees(right_leg.phi) << " LQR_R: hip "
              << LQR_R.hip_torque << ", wheel " << LQR_R.wheel_torque
              << " | LQR_L: hip " << LQR_L.hip_torque << ", wheel "
              << LQR_L.wheel_torque << " | motor wheel R/L "
              << right_wheel_torque << ", " << left_wheel_torque
              << " | x " << sensor_data.base_link.distance << ", v "
              << sensor_data.base_link.velocity << " | target "
              << keyboard_targets.target_distance << ", "
              << keyboard_targets.target_velocity << std::endl;
  }
  ++step_count;
  (void)m;
  (void)d;
}

void AfterStep(const mjModel* m, const mjData* d) {
  static int step_count = 0;
  if (step_count % 120 == 0) {
    
    // PrintSensors(m, d)
  
  }
  ++step_count;
}

}  // namespace wheel_leg
