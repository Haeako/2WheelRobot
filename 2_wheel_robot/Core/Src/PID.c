#include "pid.h"


float PID_motor_calculate(PIDParam *k, PIDError *err, float setpoint, float current, float dt)
{
    float error = setpoint - current;
    float ff = k->Kff * setpoint;
    // Proportional
    float P = k->Kp * error;

    // Integral
    err->integral += error * dt;

    // Anti wind-up
    if (err->integral > 100) err->integral = 100;
    if (err->integral < -100) err->integral = -100;

    float I = k->Ki * err->integral;

    // Derivative
    if (dt < 0.0001f) dt = 0.0001f;

    float derivative = (error - err->prevError) / dt;
    float D = k->Kd * derivative;

    err->prevError = error;

    // Raw output
    float output = P + I + D + ff;

    // Clamp to ±100%
    if (output > 100.0f) output = 100.0f;
    if (output < -100.0f) output = -100.0f;

    return output;
}
