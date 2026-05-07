/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   pid.h
 * @brief  Generic PID controller with anti-windup interface.
 *
 *
 * @author Ján Skovajsa
 * @date   20.02.2025
 */

#ifndef PID_H_
#define PID_H_

#include <stdint.h>
#include <stdbool.h>

/*******************************************************************************
 * Types
 ******************************************************************************/

/** @brief Tuning parameters and output limits for one PID controller. */
typedef struct {
    float kp;                 /**< Proportional gain */
    float ki;                 /**< Integral gain */
    float kd;                 /**< Derivative gain */
    float outputMin;          /**< Lower output clamp */
    float outputMax;          /**< Upper output clamp */
    float integralMin;        /**< Lower integral clamp */
    float integralMax;        /**< Upper integral clamp */
    float derivativeFilter;   /**< Derivative low-pass coefficient (0–1) */
} pid_config_t;

/** @brief Runtime state for one PID controller instance. */
typedef struct {
    pid_config_t config;
    float        integral;             /**< Accumulated integral term */
    float        previousError;        /**< Error from the previous update */
    float        previousDerivative;   /**< Filtered derivative from the previous update */
    float        setpoint;             /**< Target value */
    uint32_t     updateCount;          /**< Number of PID_Update() calls since init */
    bool         initialized;
} pid_controller_t;

/*******************************************************************************
 * API
 ******************************************************************************/

/**
 * @brief Initialise a PID controller with individual gain values.
 * @param pid        Controller instance to initialise.
 * @param kp         Proportional gain.
 * @param ki         Integral gain.
 * @param kd         Derivative gain.
 * @param outputMin  Lower output clamp.
 * @param outputMax  Upper output clamp.
 */
void PID_InitSimple(pid_controller_t *pid, float kp, float ki, float kd,
                    float outputMin, float outputMax);

/**
 * @brief Set the target value (setpoint).
 * @param pid       Controller instance.
 * @param setpoint  Desired process variable value.
 */
void PID_SetSetpoint(pid_controller_t *pid, float setpoint);

/**
 * @brief Compute one control output from a new measurement.
 * @param pid          Controller instance.
 * @param measurement  Current process variable reading.
 * @param dt           Time since last call.
 * @return Control output clamped to [outputMin, outputMax].
 */
float PID_Update(pid_controller_t *pid, float measurement, float dt);

/**
 * @brief Update PID gains at runtime.
 * @param pid  Controller instance.
 * @param kp   New proportional gain.
 * @param ki   New integral gain.
 * @param kd   New derivative gain.
 */
void PID_SetGains(pid_controller_t *pid, float kp, float ki, float kd);

#endif /* PID_H_ */
