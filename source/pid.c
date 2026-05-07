/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   pid.c
 * @brief  Generic PID controller with anti-windup implementation.
 *
 *
 * @author Ján Skovajsa
 * @date   20.02.2025
 */


#include "pid.h"
#include <stddef.h>

/*******************************************************************************
 * Private Functions
 ******************************************************************************/

/**
 * @brief Clamp value between min and max
 */
static inline float PID_Clamp(float value, float min, float max)
{
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

/*******************************************************************************
 * Public API Implementation
 ******************************************************************************/

void PID_InitSimple(pid_controller_t *pid, float kp, float ki, float kd,
                    float outputMin, float outputMax)
{
    if (pid == NULL)
    {
        return;
    }

    /* Set basic configuration */
    pid->config.kp = kp;
    pid->config.ki = ki;
    pid->config.kd = kd;
    pid->config.outputMin = outputMin;
    pid->config.outputMax = outputMax;

    /* Set default integral limits (50% of output range) */
    float outputRange = outputMax - outputMin;
    pid->config.integralMin = -(outputRange / 2.0f);
    pid->config.integralMax = (outputRange / 2.0f);

    /* Set default derivative filter (10% smoothing) */
    pid->config.derivativeFilter = 0.1f;

    /* Initialize state variables */
    pid->integral = 0.0f;
    pid->previousError = 0.0f;
    pid->previousDerivative = 0.0f;
    pid->setpoint = 0.0f;
    pid->updateCount = 0;
    pid->initialized = true;
}

void PID_SetSetpoint(pid_controller_t *pid, float setpoint)
{
    if (pid == NULL || !pid->initialized)
    {
        return;
    }

    pid->setpoint = setpoint;
}

float PID_Update(pid_controller_t *pid, float measurement, float dt)
{
    if (pid == NULL || !pid->initialized || dt <= 0.0f)
    {
        return 0.0f;
    }
    float error = pid->setpoint - measurement;

    float proportional = pid->config.kp * error;

    /* Accumulate integral with anti-windup */
    pid->integral += error * dt;
    pid->integral = PID_Clamp(pid->integral,
                             pid->config.integralMin,
                             pid->config.integralMax);

    float integral = pid->config.ki * pid->integral;

    float derivative = (error - pid->previousError) / dt;

    /* Apply low-pass filter to derivative (reduce noise) */
    derivative = pid->config.derivativeFilter * derivative +
                (1.0f - pid->config.derivativeFilter) * pid->previousDerivative;

    float derivativeTerm = pid->config.kd * derivative;

    /* Save for next iteration */
    pid->previousError = error;
    pid->previousDerivative = derivative;

    float output = proportional + integral + derivativeTerm;

    output = PID_Clamp(output, pid->config.outputMin, pid->config.outputMax);

    pid->updateCount++;

    return output;
}

void PID_SetGains(pid_controller_t *pid, float kp, float ki, float kd)
{
    if (pid == NULL || !pid->initialized)
    {
        return;
    }

    if (ki != pid->config.ki)
   {
	   pid->integral           = 0.0f;
	   pid->previousDerivative = 0.0f;  /* clear derivative to avoid spike */
   }

    pid->config.kp = kp;
    pid->config.ki = ki;
    pid->config.kd = kd;
}

