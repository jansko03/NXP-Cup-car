/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   servo.h
 * @brief  Steering servo PWM driver interface.
 *
 *
 * @author Ján Skovajsa
 * @date   12.10.2025
 */

#ifndef SERVO_H_
#define SERVO_H_

#include <stdint.h>
#include <stdbool.h>

/*******************************************************************************
 * Configuration
 ******************************************************************************/

#define SERVO_TPM_BASE          TPM2
#define SERVO_CHANNEL           0U
#define SERVO_TPM_PRESCALE      kTPM_Prescale_Divide_64
#define SERVO_PWM_FREQUENCY     50U
#define TPM2_SOURCE_CLOCK       CLOCK_GetFreq(kCLOCK_McgIrc48MClk)

#define SERVO_ANGLE_MIN         -40
#define SERVO_ANGLE_MAX         40
#define SERVO_PULSE_SAFE_MIN    550U
#define SERVO_PULSE_SAFE_MAX    1750U
#define SERVO_PULSE_CENTER      1150U
#define SERVO_ANGLE_CENTER      0
#define SERVO_PULSE_PER_DEGREE  15
#define SERVO_INIT_DUTY_PERCENT 7U

/*******************************************************************************
 * API
 ******************************************************************************/

/**
 * @brief Initialize servo (TPM/PWM). Centers servo on success.
 * @return true on success, false on PWM setup failure
 */
bool Servo_Init(void);

/**
 * @brief Set servo steering angle.
 * @param angle Degrees from center (SERVO_ANGLE_MIN … SERVO_ANGLE_MAX)
 */
void Servo_SetAngle(int16_t angle);

#endif /* SERVO_H_ */
