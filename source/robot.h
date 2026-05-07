/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   robot.h
 * @brief  Robot FSM interface: states, run modes, and button handling.
 *
 *
 * @author Ján Skovajsa
 * @date   18.03.2026
 */

#ifndef ROBOT_H_
#define ROBOT_H_

#include <stdint.h>

/*******************************************************************************
 * Types
 ******************************************************************************/

typedef enum {
    ROBOT_STATE_IDLE = 0,
    ROBOT_STATE_START_RUNNING,
    ROBOT_STATE_RUNNING,
    ROBOT_STATE_ARMING,
    ROBOT_STATE_STOPPING,
    ROBOT_STATE_STOPPED,
    ROBOT_STATE_DEBUG,
} robot_state_t;

typedef enum {
    DEBUG_MODE_OFF = 0,
    DEBUG_MODE_CAMERA,
    DEBUG_MODE_SENSORS,
    DEBUG_MODE_SERVO,
    DEBUG_MODE_SERVO_QUIET,
    DEBUG_MODE_CALIBRATE,
} debug_mode_t;

/*******************************************************************************
 * API
 ******************************************************************************/

/** @brief Initialise GPIO pins (buttons, light, LEDs) and reset robot state. */
void Robot_Init(void);

/** @brief Poll button 1 — transitions IDLE to running/debug */
void Robot_HandleButton1(void);

/** @brief Poll button 2 — cycles modes while IDLE. */
void Robot_HandleButton2(void);

/** @brief Execute one state-machine tick. */
void Robot_Run(void);

#endif /* ROBOT_H_ */
