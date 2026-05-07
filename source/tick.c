/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   tick.c
 * @brief  RTC-based elapsed-time counter implementation.
 *
 *
 * @author Ján Skovajsa
 * @date   30.03.2026
 */

#include "tick.h"
#include "fsl_rtc.h"

void Tick_Init(void)
{
    rtc_config_t config;
    RTC_GetDefaultConfig(&config);
    RTC_Init(RTC, &config);   /* handles TIF internally */
    RTC_StartTimer(RTC);
}

uint32_t Tick_GetSeconds(void)
{
    return RTC->TSR;
}
