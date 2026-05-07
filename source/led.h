/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   led.h
 * @brief  RGB LED control macros for FRDM-KL27Z board.
 *
 *
 * @author Ján Skovajsa
 * @date   14.02.2025
 */

#ifndef LED_H_
#define LED_H_

#include "fsl_gpio.h"
#include "board.h"
#include <stdint.h>

/* Board RGB LED — active-low outputs */
static inline void LED_SetRGB(uint8_t r, uint8_t g, uint8_t b)
{
    GPIO_PinWrite(BOARD_LED_RED_GPIO,   BOARD_LED_RED_GPIO_PIN,   r ? 0U : 1U);
    GPIO_PinWrite(BOARD_LED_GREEN_GPIO, BOARD_LED_GREEN_GPIO_PIN, g ? 0U : 1U);
    GPIO_PinWrite(BOARD_LED_BLUE_GPIO,  BOARD_LED_BLUE_GPIO_PIN,  b ? 0U : 1U);
}

static inline void LED_Off(void)   { LED_SetRGB(0U, 0U, 0U); }
static inline void LED_Red(void)   { LED_SetRGB(1U, 0U, 0U); }
static inline void LED_Green(void) { LED_SetRGB(0U, 1U, 0U); }
static inline void LED_Blue(void)  { LED_SetRGB(0U, 0U, 1U); }

/* Mode-indexed colour: 0=BEAST(red) 1=FAST(green) 2=SAFE(blue) 3=DEBUG(white) */
static inline void LED_ShowMode(uint8_t mode)
{
    switch (mode) {
        case 0:  LED_SetRGB(1U, 0U, 0U); break;
        case 1:  LED_SetRGB(0U, 1U, 0U); break;
        case 2:  LED_SetRGB(0U, 0U, 1U); break;
        case 3:  LED_SetRGB(1U, 1U, 1U); break;
        default: LED_SetRGB(1U, 1U, 0U); break;
    }
}

#endif /* LED_H_ */
