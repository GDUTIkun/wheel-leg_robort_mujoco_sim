#ifndef WHEEL_LEG_SIMULATE_TOOLS_SENSOR_H_
#define WHEEL_LEG_SIMULATE_TOOLS_SENSOR_H_

#include <mujoco/mujoco.h>

namespace wheel_leg {

void PrintSensors(const mjModel* m, const mjData* d);

double ReadScalarSensor(const mjModel* m, const mjData* d,
                        const char* sensor_name);

double GetAbsoluteJointAngle(const mjModel* m, const mjData* d,
                             const char* joint_name);

}  // namespace wheel_leg

#endif
