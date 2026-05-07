/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   motors.c
 * @brief  ESC motor driver wih PWM control implementation.
 *
 *
 * @author Ján Skovajsa
 * @date   14.10.2025
 */

#include "motors.h"
#include "fsl_tpm.h"
#include "fsl_clock.h"
#include "fsl_debug_console.h"
#include "clock_config.h"

/*******************************************************************************
 * Private helpers
 ******************************************************************************/

/* Clamp value to [minVal, maxVal] */
static int32_t ClampValue(int32_t value, int32_t minVal, int32_t maxVal)
{
    if (value < minVal) return minVal;
    if (value > maxVal) return maxVal;
    return value;
}

/* Linear map from [inMin,inMax] to [outMin,outMax], clamped */
static uint16_t MapValue(int32_t value, int32_t inMin, int32_t inMax,
                         uint16_t outMin, uint16_t outMax)
{
    value = ClampValue(value, inMin, inMax);
    return (uint16_t)(((value - inMin) * (outMax - outMin)) / (inMax - inMin) + outMin);
}

/* Write TPM compare register: base + clamped ticks */
static void SetPulseWidth(uint16_t ticks, uint8_t channel)
{
    ticks = (uint16_t)ClampValue((int32_t)ticks, 0, (int32_t)MOTOR_PULSE_RANGE);
    MOTOR_TPM_BASE->CONTROLS[channel].CnV = MOTOR_PULSE_BASE + ticks;
}

/*******************************************************************************
 * API
 ******************************************************************************/

void Motors_SetSpeeds(int32_t leftSpeed, int32_t rightSpeed)
{
    /* Forward drive maps to negative offset — motor wiring is inverted */
    int32_t leftClamped  = ClampValue(-leftSpeed,  MOTOR_SPEED_MIN, MOTOR_SPEED_MAX);
    int32_t rightClamped = ClampValue(-rightSpeed, MOTOR_SPEED_MIN, MOTOR_SPEED_MAX);

    uint16_t leftMapped  = MapValue(leftClamped,  MOTOR_SPEED_MIN, MOTOR_SPEED_MAX,
                                    MOTOR_PULSE_MIN, MOTOR_PULSE_MAX);
    uint16_t rightMapped = MapValue(rightClamped, MOTOR_SPEED_MIN, MOTOR_SPEED_MAX,
                                    MOTOR_PULSE_MAX, MOTOR_PULSE_MIN);

    SetPulseWidth((uint16_t)(leftMapped  + MOTOR_LEFT_COMPENSATION),  MOTOR_LEFT_CHANNEL);
    SetPulseWidth((uint16_t)(rightMapped + MOTOR_RIGHT_COMPENSATION), MOTOR_RIGHT_CHANNEL);
}



void Motors_Init(void)
{
    tpm_config_t tpmConfig;
    tpm_chnl_pwm_signal_param_t pwmParams[2];

    pwmParams[0].chnlNumber       = (tpm_chnl_t)MOTOR_LEFT_CHANNEL;
    pwmParams[0].level            = kTPM_HighTrue;
    pwmParams[0].dutyCyclePercent = MOTOR_INIT_DUTY_PERCENT;

    pwmParams[1].chnlNumber       = (tpm_chnl_t)MOTOR_RIGHT_CHANNEL;
    pwmParams[1].level            = kTPM_HighTrue;
    pwmParams[1].dutyCyclePercent = MOTOR_INIT_DUTY_PERCENT;

    TPM_GetDefaultConfig(&tpmConfig);
    tpmConfig.prescale = MOTOR_TPM_PRESCALE;
    TPM_Init(MOTOR_TPM_BASE, &tpmConfig);

    TPM_SetupPwm(MOTOR_TPM_BASE, pwmParams, 2U, kTPM_CenterAlignedPwm,
                 MOTOR_PWM_FREQUENCY, TPM0_SOURCE_CLOCK);

    TPM_StartTimer(MOTOR_TPM_BASE, kTPM_SystemClock);

    Motors_SetSpeeds(MOTOR_DEFAULT_SPEED, MOTOR_DEFAULT_SPEED);
    SDK_DelayAtLeastUs(MOTOR_ESC_STARTUP_DELAY_US, CLOCK_GetFreq(kCLOCK_CoreSysClk));

    PRINTF("Motors initialized successfully\r\n");
}
