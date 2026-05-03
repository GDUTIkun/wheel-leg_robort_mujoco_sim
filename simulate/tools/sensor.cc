#include "sensor.h"

#include <array>
#include <cmath>
#include <cstring>
#include <iostream>

namespace wheel_leg {
namespace {

struct SensorSpec {
  const char* label;
  const char* pos_sensor;
  const char* vel_sensor;
};

constexpr double kPi = 3.14159265358979323846;
constexpr double kLeftHipOffsetDeg = 143.944;
constexpr double kRightHipOffsetDeg = 145.56;
constexpr double kLeftKneeOffsetDeg = 26.04;
constexpr double kRightKneeOffsetDeg = 33.843;

double DegreesToRadians(double degrees) {
  return degrees * kPi / 180.0;
}

double RadiansToDegrees(double radians) {
  return radians * 180.0 / kPi;
}

constexpr std::array<SensorSpec, 6> kTrackedJoints = {{
    {"left_knee", "left_knee_encoder", "left_knee_encoder_vel"},
    {"right_knee", "right_knee_encoder", "right_knee_encoder_vel"},
    {"left_hip", "left_hip_encoder", "left_hip_encoder_vel"},
    {"right_hip", "right_hip_encoder", "right_hip_encoder_vel"},
    // {"left_wheel", "left_wheel_encoder", "left_wheel_encoder_vel"},
    // {"right_wheel", "right_wheel_encoder", "right_wheel_encoder_vel"},
    {"left_calf", "left_calf_encoder", "left_calf_encoder_vel"},
    {"right_calf", "right_calf_encoder", "right_calf_encoder_vel"},
}};

}  // namespace

double ReadScalarSensor(const mjModel* m, const mjData* d,
                        const char* sensor_name) {
  int id = mj_name2id(m, mjOBJ_SENSOR, sensor_name);
  if (id < 0) {
    std::cout << " [missing:" << sensor_name << "]";
    return 0.0;
  }
  return d->sensordata[m->sensor_adr[id]];
}

double GetAbsoluteJointAngle(const mjModel* m, const mjData* d,
                             const char* joint_name) {
  const double left_hip = ReadScalarSensor(m, d, "left_hip_encoder");
  const double right_hip = ReadScalarSensor(m, d, "right_hip_encoder");
  const double left_knee = ReadScalarSensor(m, d, "left_knee_encoder");
  const double right_knee = ReadScalarSensor(m, d, "right_knee_encoder");

  if (std::strcmp(joint_name, "left_hip_joint") == 0) {
    return left_hip + DegreesToRadians(kLeftHipOffsetDeg);
  }
  if (std::strcmp(joint_name, "right_hip_joint") == 0) {
    return right_hip + DegreesToRadians(kRightHipOffsetDeg);
  }
  if (std::strcmp(joint_name, "left_knee_joint") == 0) {
    return left_hip + left_knee + DegreesToRadians(kLeftKneeOffsetDeg);
  }
  if (std::strcmp(joint_name, "right_knee_joint") == 0) {
    return right_hip + right_knee + DegreesToRadians(kRightKneeOffsetDeg);
  }
  if (std::strcmp(joint_name, "left_calf_joint") == 0) {
    return kPi - DegreesToRadians(kLeftHipOffsetDeg)
           + left_knee + DegreesToRadians(kLeftKneeOffsetDeg);
  }
  if (std::strcmp(joint_name, "right_calf_joint") == 0) {
    return  kPi  - DegreesToRadians(kRightHipOffsetDeg)
           + right_knee + DegreesToRadians(kRightKneeOffsetDeg);
  }

  std::cout << " [unknown-joint:" << joint_name << "]";
  return 0.0;
}

void PrintSensors(const mjModel* m, const mjData* d) {
  std::cout << "[joint]";
  // for (const auto& joint : kTrackedJoints) {
  //   const double pos = ReadScalarSensor(m, d, joint.pos_sensor);
  //   const double vel = ReadScalarSensor(m, d, joint.vel_sensor);
  //   std::cout << " " << joint.label
  //             << "(q=" << RadiansToDegrees(pos)
  //             << ", dq=" << RadiansToDegrees(vel) << ")";
  // }

  std::cout << " [chain]"
            << " left_hip_abs=" << RadiansToDegrees(GetAbsoluteJointAngle(m, d, "left_hip_joint"))
            << " right_hip_abs=" << RadiansToDegrees(GetAbsoluteJointAngle(m, d, "right_hip_joint"))
            << " left_knee_abs=" << RadiansToDegrees(GetAbsoluteJointAngle(m, d, "left_knee_joint"))
            << " right_knee_abs=" << RadiansToDegrees(GetAbsoluteJointAngle(m, d, "right_knee_joint"))
            << " left_calf_abs=" << RadiansToDegrees(GetAbsoluteJointAngle(m, d, "left_calf_joint"))
            << " right_calf_abs=" << RadiansToDegrees(GetAbsoluteJointAngle(m, d, "right_calf_joint"));
  std::cout << std::endl;
}

}  // namespace wheel_leg
