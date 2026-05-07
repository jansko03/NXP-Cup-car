/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   main.c
 * @brief  Line-following robot entry point and hardware initialisation.
 *
 *
 * @author Ján Skovajsa
 * @date   12.02.2025
 */

#include "board.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_debug_console.h"

#include "led.h"
#include "tick.h"
#include "steering.h"
#include "robot.h"
#include "servo.h"
#include "motors.h"
#include "tsl1401.h"
#include "sensor_board.h"

/*******************************************************************************
 * Hardware initialisation
 ******************************************************************************/

/* Initialize all peripherals and returns false if fails any step */
static bool Hardware_Init(void)
{
    BOARD_InitBootPins();
    BOARD_InitBootClocks();
    BOARD_InitBootPeripherals();
    BOARD_InitDebugConsole();

    Tick_Init();
    Robot_Init();       /* GPIO pins + initial state */
    SensorBoard_Init();
    Steering_Init();

    if (!Servo_Init()) {
        PRINTF("ERROR: Servo init failed\r\n");
        return false;
    }

    LED_Blue();
    Motors_Init();
    LED_Off();

    TSL1401_Init();
    TSL1401_StartAcquisition();

    PRINTF("Hardware initialised\r\n");
    return true;
}

/*******************************************************************************
 * Entry point
 ******************************************************************************/

int main(void)
{
    if (!Hardware_Init()) {
        while (1) { /* Halt on fatal error */ }
    }

    while (1) {
        Robot_HandleButton1();
        Robot_HandleButton2();
        Robot_Run();
    }

    return 0;
}
