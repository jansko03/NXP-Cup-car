/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   servo.c
 * @brief  Steering servo PWM driver implementation.
 *
 *
 * @author Ján Skovajsa
 * @date   12.10.2025
 */

#include "servo.h"
#include "fsl_tpm.h"
#include "fsl_clock.h"
#include "fsl_debug_console.h"
#include "peripherals.h"

/*******************************************************************************
 * Private helpers
 ******************************************************************************/

/* Clamp value to [minVal, maxVal] */
static int16_t ClampValue(int16_t value, int16_t minVal, int16_t maxVal)
{
    if (value < minVal) return minVal;
    if (value > maxVal) return maxVal;
    return value;
}

/* Convert steering angle in degrees to TPM pulse-width ticks */
static uint16_t AngleToPulse(int16_t angle)
{
    angle = ClampValue(angle, SERVO_ANGLE_MIN, SERVO_ANGLE_MAX);

    int32_t pulse = (int32_t)SERVO_PULSE_CENTER + ((int32_t)angle * SERVO_PULSE_PER_DEGREE);

    if (pulse < (int32_t)SERVO_PULSE_SAFE_MIN) pulse = (int32_t)SERVO_PULSE_SAFE_MIN;
    if (pulse > (int32_t)SERVO_PULSE_SAFE_MAX) pulse = (int32_t)SERVO_PULSE_SAFE_MAX;

    return (uint16_t)pulse;
}

/*******************************************************************************
 * API
 ******************************************************************************/

void Servo_SetAngle(int16_t angle)
{
    SERVO_TPM_BASE->CONTROLS[SERVO_CHANNEL].CnV = AngleToPulse(angle);
}

static void Servo_SetCenter(void)
{
    Servo_SetAngle(SERVO_ANGLE_CENTER);
}

bool Servo_Init(void)
{
    tpm_config_t tpmConfig;
    tpm_chnl_pwm_signal_param_t pwmParam;

    pwmParam.chnlNumber       = (tpm_chnl_t)SERVO_CHANNEL;
    pwmParam.level            = kTPM_HighTrue;
    pwmParam.dutyCyclePercent = SERVO_INIT_DUTY_PERCENT;   /* ~1.5 ms at 50 Hz = center */

    CLOCK_SetTpmClock(1U);

    TPM_GetDefaultConfig(&tpmConfig);
    tpmConfig.prescale = SERVO_TPM_PRESCALE;
    TPM_Init(SERVO_TPM_BASE, &tpmConfig);

    if (TPM_SetupPwm(SERVO_TPM_BASE, &pwmParam, 1U, kTPM_EdgeAlignedPwm,
                     SERVO_PWM_FREQUENCY, TPM2_SOURCE_CLOCK) != kStatus_Success) {
        PRINTF("Servo PWM setup failed\r\n");
        return false;
    }

    TPM_StartTimer(SERVO_TPM_BASE, kTPM_SystemClock);
    Servo_SetCenter();

    PRINTF("Servo initialized successfully\r\n");
    return true;
}
