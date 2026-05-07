/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   steering.c
 * @brief  PID steering control and run-mode parameter implementation.
 *
 *
 * @author Ján Skovajsa
 * @date   28.03.2026
 */

#include "steering.h"
#include "pid.h"
#include "tsl1401.h"
#include "servo.h"
#include "motors.h"
#include "led.h"
#include "fsl_debug_console.h"
#include <math.h>

/*******************************************************************************
 * Configuration
 ******************************************************************************/

#define PID_KP              1.0f
#define PID_KI              0.0f
#define PID_KD              0.074f
#define PID_MIN_OUTPUT     -40.0f
#define PID_MAX_OUTPUT      40.0f
#define PID_SETPOINT        64.0f
#define PID_SAMPLE_TIME_S   0.008f

#define FAST_PID_THRESH         13.0f
#define SPEEDUP_GOOD_COUNT      4U
#define SPEEDUP_MIN_GAP         25U
#define EXIT_BAD_COUNT          2U
#define STEERING_GRACE_MAX_FRAMES 6U

/*******************************************************************************
 * Run mode table
 ******************************************************************************/

const run_mode_t k_steeringModes[STEERING_MODE_COUNT] = {
    /*  Name    slow  fast    kp     ki      kd      kpF    kdF  */
    { "BEAST",   30,   45,   0.8f,  0.0f,  0.074f,  0.35f, 0.03f },
    { "FAST",    25,   40,   0.8f,  0.0f,  0.074f,  0.35f, 0.03f },
    { "SAFE",    22,   35,   1.0f,  0.0f,  0.074f,  0.4f,  0.04f },
};

/*******************************************************************************
 * Module-level state
 ******************************************************************************/

static pid_controller_t g_pid;
static uint8_t          g_modeIndex  = 0U;
static bool             g_needsReset = false;

/*******************************************************************************
 * Private helpers
 ******************************************************************************/

/*******************************************************************************
 * API
 ******************************************************************************/

void Steering_Init(void)
{
    PID_InitSimple(&g_pid, PID_KP, PID_KI, PID_KD, PID_MIN_OUTPUT, PID_MAX_OUTPUT);
    PID_SetSetpoint(&g_pid, PID_SETPOINT);
}

void Steering_SetMode(uint8_t modeIndex)
{
    if (modeIndex >= STEERING_MODE_COUNT) return;
    g_modeIndex = modeIndex;
    const run_mode_t *m = &k_steeringModes[modeIndex];
    PID_SetGains(&g_pid, m->kp, m->ki, m->kd);
}

void Steering_Reset(void)
{
    g_needsReset = true;
}

bool Steering_Update(bool setMotors)
{
    /* No new frame since last TSL1401_ResetCounter() - nothing to process */
    if (TSL1401_GetAcquisitionCount() <= 1) return false;

    static tsl1401_line_data_t s_prevData = {
        .leftEdgePosition  = 0,
        .rightEdgePosition = 127,
        .centerPosition    = 64,
        .leftEdgeValid     = false,
        .rightEdgeValid    = false,
        .lineDetected      = false,
        .bothLostFrames    = 0,
        .reacquireFrames   = 0,
    };

    static bool    s_isFastPID    = false;
    static uint8_t s_goodCount    = 0U;
    static uint8_t s_badCount     = 0U;
    static uint8_t s_speedupGap   = 0U;  /* frames since last speed change, capped at 255 */
    static int32_t s_currentSpeed = 0;
    static uint8_t s_noLineFrames = 0U;

    const run_mode_t *m = &k_steeringModes[g_modeIndex];

    if (g_needsReset) {
        s_isFastPID    = false;
        s_goodCount    = 0U;
        s_badCount     = 0U;
        s_speedupGap   = 0U;
        s_noLineFrames = 0U;
        s_currentSpeed = m->speedNormal;
        g_needsReset   = false;
    }

    uint32_t pixelData[TSL1401_PIXEL_COUNT];
    TSL1401_GetPixelData(pixelData, TSL1401_PIXEL_COUNT);

    tsl1401_line_data_t lineData;
    TSL1401_ProcessImage(pixelData, &lineData, &s_prevData, false);
    TSL1401_ResetCounter();

    if (!lineData.lineDetected) {
        Servo_SetAngle(0);
        s_prevData     = lineData;
        s_noLineFrames++;
        s_badCount     = 0U;
        LED_Blue();
        return true;
    }

    s_prevData = lineData;

    /* Grace period after intersection: credit good frames proportional to how long line was lost */
    if (s_noLineFrames > 0U) {
        uint8_t grace  = (s_noLineFrames > STEERING_GRACE_MAX_FRAMES) ? STEERING_GRACE_MAX_FRAMES : s_noLineFrames;
        s_noLineFrames = 0U;
        s_badCount     = 0U;
        s_goodCount    = grace;
    }

    float pidOutput = PID_Update(&g_pid, (float)lineData.centerPosition, PID_SAMPLE_TIME_S);
    Servo_SetAngle((int32_t)pidOutput);

    float absPid    = pidOutput < 0.0f ? -pidOutput : pidOutput;
    bool  bothEdges = lineData.leftEdgeValid && lineData.rightEdgeValid;
    bool  isGood    = bothEdges && (absPid < FAST_PID_THRESH);

    if (s_speedupGap < 255U) s_speedupGap++;

    if (isGood)
    {
        s_badCount = 0U;

        if (!s_isFastPID) {
            s_isFastPID = true;
            PID_SetGains(&g_pid, m->kpFast, m->ki, m->kdFast);
            PRINTF("FAST PID on\r\n");
        }

        s_goodCount++;

        if (s_goodCount >= SPEEDUP_GOOD_COUNT &&
            s_speedupGap >= SPEEDUP_MIN_GAP   &&
            s_currentSpeed < m->speedFast)
        {
            s_currentSpeed = m->speedFast;
            PID_SetGains(&g_pid, m->kpFast, m->ki, m->kdFast);
            if (setMotors) Motors_SetSpeeds(s_currentSpeed, s_currentSpeed);
            PRINTF("FAST speed on\r\n");
        }

        LED_Green();
    }
    else
    {
        s_goodCount = 0U;
        s_badCount++;

        if (s_badCount >= EXIT_BAD_COUNT && s_isFastPID) {
            s_isFastPID    = false;
            s_badCount     = 0U;
            s_speedupGap   = 0U;
            s_goodCount    = 0U;
            s_currentSpeed = m->speedNormal;
            PID_SetGains(&g_pid, m->kp, m->ki, m->kd);
            if (setMotors) Motors_SetSpeeds(s_currentSpeed, s_currentSpeed);
            PRINTF("NORMAL mode\r\n");
        }

        /* Zero ki when only one edge is visible to suppress integrator windup during reacquisition */
        if (bothEdges && !s_isFastPID) {
            PID_SetGains(&g_pid, m->kp, m->ki, m->kd);
        } else if (!bothEdges && !s_isFastPID) {
            PID_SetGains(&g_pid, m->kp, 0.0f, m->kd);
        }

        LED_Red();
    }

    return true;
}

bool Steering_DebugServo(bool verbose)
{
    if (TSL1401_GetAcquisitionCount() <= 1) return false;

    static tsl1401_line_data_t s_prevData = {
        .leftEdgePosition  = 0,
        .rightEdgePosition = 0,
        .centerPosition    = 64,
        .leftEdgeValid     = false,
        .rightEdgeValid    = false,
        .lineDetected      = false,
    };

    uint32_t pixelData[TSL1401_PIXEL_COUNT];
    TSL1401_GetPixelData(pixelData, TSL1401_PIXEL_COUNT);

    tsl1401_line_data_t lineData;
    TSL1401_ProcessImage(pixelData, &lineData, &s_prevData, verbose);
    TSL1401_ResetCounter();

    s_prevData = lineData;

    if (lineData.lineDetected) {
        float pidOutput = PID_Update(&g_pid, (float)lineData.centerPosition, PID_SAMPLE_TIME_S);
        Servo_SetAngle((int32_t)pidOutput);
    } else {
        Servo_SetAngle(0);
        PRINTF("SERVO: no line\r\n");
    }

    return true;
}
