#ifndef PID_H_
#define PID_H_

#include <stdint.h>

typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    float Kff;

} PIDParam;

typedef struct
{
    float prevError;
    float integral;
    float derivative;

} PIDState;

typedef struct
{
    float alpha;
    float gyroFiltered;

} GyroFilterState;

float PID_Angle_Update(PIDParam *k,
                       PIDState *state,
                       GyroFilterState *filter,
                       float setpoint,
                       float angle,
                       float gyro);

float PID_Motor_Update(PIDParam *k,
                       PIDState *state,
                       float setpoint,
                       float current,
                       float dt);

void PID_Reset(PIDState *state);

#endif
