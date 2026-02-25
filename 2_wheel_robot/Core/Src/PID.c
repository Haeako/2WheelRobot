#include "pid.h"
#include <math.h>

#define OUTPUT_LIMIT 100.0f
#define INTEGRAL_LIMIT 100.0f
#define ERROR_DEADBAND 0.03f

void PID_Reset(PIDState *state)
{
    state->prevError = 0.0f;
    state->integral = 0.0f;
    state->derivative = 0.0f;
}

float PID_Angle_Update(PIDParam *k, PIDState *state, GyroFilterState *filter,
                       float setpoint,
                       float angle,
                       float gyro)
{
    float error = setpoint - angle;

    if (fabsf(error) < ERROR_DEADBAND)
        error = 0.0f;

    float P = k->Kp * error;

    float gyroFiltered =
        filter->alpha * gyro +
        (1.0f - filter->alpha) * filter->gyroFiltered;

    filter->gyroFiltered = gyroFiltered;

    float D = -k->Kd * gyroFiltered;

    state->prevError = error;
    state->derivative = D;

    float output = P + D;

    if (output > OUTPUT_LIMIT) output = OUTPUT_LIMIT;
    if (output < -OUTPUT_LIMIT) output = -OUTPUT_LIMIT;

    return output;
}

float PID_Motor_Update(PIDParam *k, PIDState *state, float setpoint, float current, float dt)
{
    if (dt < 0.0001f)
        dt = 0.0001f;

    float error = setpoint - current;

    float P = k->Kp * error;

    state->integral += error * dt;

    if (state->integral > INTEGRAL_LIMIT)
        state->integral = INTEGRAL_LIMIT;

    if (state->integral < -INTEGRAL_LIMIT)
        state->integral = -INTEGRAL_LIMIT;

    float I = k->Ki * state->integral;

    float derivative = (error - state->prevError) / dt;

    float D = k->Kd * derivative;

    float ff = k->Kff * setpoint;

    state->prevError = error;

    float output = P + I + D + ff;

    if (output > OUTPUT_LIMIT) output = OUTPUT_LIMIT;
    if (output < -OUTPUT_LIMIT) output = -OUTPUT_LIMIT;

    return output;
}
