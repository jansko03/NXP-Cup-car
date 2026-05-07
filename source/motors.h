/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   motors.h
 * @brief  ESC motor driver wih PWM control interface.
 *
 *
 * @author Ján Skovajsa
 * @date   14.10.2025
 */

#ifndef MOTORS_H_
#define MOTORS_H_

#include <stdint.h>

/*******************************************************************************
 * Configuration
 ******************************************************************************/

#define MOTOR_TPM_BASE              TPM0
#define MOTOR_LEFT_CHANNEL          1U
#define MOTOR_RIGHT_CHANNEL         2U
#define MOTOR_TPM_PRESCALE          kTPM_Prescale_Divide_16
#define MOTOR_PWM_FREQUENCY         400U
#define TPM0_SOURCE_CLOCK           CLOCK_GetFreq(kCLOCK_McgIrc48MClk)

#define MOTOR_SPEED_MIN             -100
#define MOTOR_SPEED_MAX             100

#define MOTOR_PULSE_MIN             150U
#define MOTOR_PULSE_MAX             1250U
#define MOTOR_PULSE_BASE            1500U
#define MOTOR_PULSE_RANGE           1500U

#define MOTOR_DEFAULT_SPEED         0
#define MOTOR_INIT_DUTY_PERCENT     10U
#define MOTOR_ESC_STARTUP_DELAY_US  3000000U

#define MOTOR_LEFT_COMPENSATION     23
#define MOTOR_RIGHT_COMPENSATION    0

/*******************************************************************************
 * API
 ******************************************************************************/

/**
 * @brief Initialize motor control (TPM/PWM).
 */
void Motors_Init(void);

/**
 * @brief Set both motor speeds.
 *
 * @param leftSpeed  Left motor  (MOTOR_SPEED_MIN … MOTOR_SPEED_MAX)
 * @param rightSpeed Right motor (MOTOR_SPEED_MIN … MOTOR_SPEED_MAX)
 */
void Motors_SetSpeeds(int32_t leftSpeed, int32_t rightSpeed);

#endif /* MOTORS_H_ */
