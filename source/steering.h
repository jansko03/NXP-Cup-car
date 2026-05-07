/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   steering.h
 * @brief  PID steering control and run-mode parameter interface.
 *
 *
 * @author Ján Skovajsa
 * @date   28.03.2026
 */

#ifndef STEERING_H_
#define STEERING_H_

#include <stdint.h>
#include <stdbool.h>

/*******************************************************************************
 * Types
 ******************************************************************************/

typedef struct {
    const char *name;
    int32_t     speedNormal;
    int32_t     speedFast;
    float       kp, ki, kd;
    float       kpFast, kdFast;
} run_mode_t;

/*******************************************************************************
 * Configuration
 ******************************************************************************/

#define STEERING_MODE_COUNT   3U

extern const run_mode_t k_steeringModes[STEERING_MODE_COUNT];

/*******************************************************************************
 * API
 ******************************************************************************/

/** @brief Initialise the internal PID controller with default gains. */
void Steering_Init(void);

/**
 * @brief Select a run mode and apply its PID gains.
 * @param modeIndex  Index into k_steeringModes (0 .. STEERING_MODE_COUNT-1).
 */
void Steering_SetMode(uint8_t modeIndex);

/** @brief Mark state for reset — applied on the next Steering_Update call. */
void Steering_Reset(void);

/**
 * @brief Process one camera frame: update servo and optionally motor speed.
 * @param setMotors  If true, adjusts motor speed based on PID quality.
 * @return true if a frame was processed; false if the camera is not ready.
 */
bool Steering_Update(bool setMotors);

/**
 * @brief Debug-mode servo update — steers from camera with no speed changes.
 * @param verbose  If true, prints pixel data to console.
 * @return true if a frame was processed.
 */
bool Steering_DebugServo(bool verbose);

#endif /* STEERING_H_ */
