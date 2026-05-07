/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   tick.h
 * @brief  RTC-based elapsed-time counter interface.
 *
 *
 * @author Ján Skovajsa
 * @date   30.03.2026
 */

#ifndef TICK_H_
#define TICK_H_

#include <stdint.h>

/** @brief Initialise the RTC seconds counter. */
void Tick_Init(void);

/** @brief Return elapsed seconds since power-on. */
uint32_t Tick_GetSeconds(void);

#endif /* TICK_H_ */
