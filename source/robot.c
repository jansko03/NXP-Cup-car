/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   robot.c
 * @brief  Robot FSM implementation: state transitions and control loop.
 *
 *
 * @author Ján Skovajsa
 * @date   18.03.2026
 */

#include "robot.h"
#include "steering.h"
#include "led.h"
#include "tick.h"
#include "motors.h"
#include "servo.h"
#include "tsl1401.h"
#include "sensor_board.h"
#include "fsl_debug_console.h"
#include "fsl_gpio.h"
#include "board.h"
#include "peripherals.h"

/*******************************************************************************
 * Configuration
 ******************************************************************************/

#define ROBOT_MODE_DEBUG        3U
#define ROBOT_MODE_TOTAL        4U

#define STOP_AFTER_START_S      4U
#define MOTOR_SPEED_MOUSER_LAP      10

/* Distance sensor thresholds (mm) used in STOPPING state */
#define DIST_NOISE_FLOOR_MM     50U
#define DIST_INITIAL_DETECT_MM  180U
#define DIST_APPROACH_MM        150U
#define DIST_STOP_COUNT         4U
#define DIST_RESET_MM           200U

/* Button 1 — main start/stop */
#define BTN1_GPIO               BOARD_SW3_GPIO
#define BTN1_GPIO_PIN           BOARD_SW3_GPIO_PIN

/* Spot light — active-high output on GPIOE pin 24 */
#define LIGHT_GPIO              GPIOE
#define LIGHT_GPIO_PIN          24U

/*******************************************************************************
 * Module-level state
 ******************************************************************************/

static robot_state_t g_robotState      = ROBOT_STATE_IDLE;
static debug_mode_t  g_debugMode       = DEBUG_MODE_OFF;
static uint8_t       g_selectedMode    = 0U;
static uint32_t      g_startTimestampS = 0U;

/*******************************************************************************
 * Private helpers
 ******************************************************************************/

/* Read active-low SW3 button */
static inline bool Button1_IsPressed(void)
{
    return (GPIO_PinRead(BTN1_GPIO, BTN1_GPIO_PIN) == 0U);
}

/* Read active-low SW1 button */
static inline bool Button2_IsPressed(void)
{
    return (GPIO_PinRead(BOARD_SW1_GPIO, BOARD_SW1_GPIO_PIN) == 0U);
}

/* Drive the spotlight GPIO */
static inline void Light_Set(bool on)
{
    GPIO_PinWrite(LIGHT_GPIO, LIGHT_GPIO_PIN, on ? 1U : 0U);
}

/*******************************************************************************
 * API
 ******************************************************************************/

void Robot_Init(void)
{
    const gpio_pin_config_t k_in  = { kGPIO_DigitalInput,  0 };
    const gpio_pin_config_t k_out = { kGPIO_DigitalOutput, 0 };

    GPIO_PinInit(BTN1_GPIO,            BTN1_GPIO_PIN,            &k_in);
    GPIO_PinInit(BOARD_SW1_GPIO,       BOARD_SW1_GPIO_PIN,       &k_in);
    GPIO_PinInit(LIGHT_GPIO,           LIGHT_GPIO_PIN,           &k_out);
    GPIO_PinInit(BOARD_LED_RED_GPIO,   BOARD_LED_RED_GPIO_PIN,   &k_out);
    GPIO_PinInit(BOARD_LED_GREEN_GPIO, BOARD_LED_GREEN_GPIO_PIN, &k_out);
    GPIO_PinInit(BOARD_LED_BLUE_GPIO,  BOARD_LED_BLUE_GPIO_PIN,  &k_out);

    LED_Off();

    g_robotState      = ROBOT_STATE_IDLE;
    g_debugMode       = DEBUG_MODE_OFF;
    g_selectedMode    = 0U;
    g_startTimestampS = 0U;
}

void Robot_HandleButton1(void)
{
    static bool s_lastState = false;
    bool current    = Button1_IsPressed();
    bool risingEdge = current && !s_lastState;
    s_lastState     = current;

    if (!risingEdge) return;

    /* In DEBUG: button 1 cycles sub-modes */
    if (g_robotState == ROBOT_STATE_DEBUG) {
        switch (g_debugMode) {
            case DEBUG_MODE_CAMERA:
                g_debugMode = DEBUG_MODE_SENSORS;
                PRINTF("DEBUG: Sensor mode\r\n");
                break;
            case DEBUG_MODE_SENSORS:
                g_debugMode = DEBUG_MODE_SERVO;
                PRINTF("DEBUG: Servo mode\r\n");
                break;
            case DEBUG_MODE_SERVO:
                g_debugMode = DEBUG_MODE_SERVO_QUIET;
                PRINTF("DEBUG: Servo quiet\r\n");
                break;
            case DEBUG_MODE_SERVO_QUIET:
                g_debugMode = DEBUG_MODE_CALIBRATE;
                PRINTF("DEBUG: Calibrate mode\r\n");
                break;
            case DEBUG_MODE_CALIBRATE:
                g_debugMode  = DEBUG_MODE_OFF;
                g_robotState = ROBOT_STATE_IDLE;
                PRINTF("DEBUG: Off\r\n");
                break;
            default:
                break;
        }
        return;
    }

    /* In IDLE: start run or enter debug */
    if (g_robotState == ROBOT_STATE_IDLE) {
        if (g_selectedMode == ROBOT_MODE_DEBUG) {
            g_debugMode  = DEBUG_MODE_CAMERA;
            g_robotState = ROBOT_STATE_DEBUG;
            LED_SetRGB(1U, 1U, 1U);
            PRINTF("DEBUG: Camera mode\r\n");
        } else {
            const run_mode_t *m = &k_steeringModes[g_selectedMode];
            Steering_SetMode(g_selectedMode);
            Steering_Reset();
            g_robotState      = ROBOT_STATE_START_RUNNING;
            g_startTimestampS = Tick_GetSeconds();
            g_debugMode       = DEBUG_MODE_OFF;
            PRINTF("START: %s | slow=%d fast=%d\r\n",
                   m->name, (int)m->speedNormal, (int)m->speedFast);
        }
        return;
    }

    /* Any other state -> emergency stop */
    Motors_SetSpeeds(0, 0);
    Servo_SetAngle(0);
    g_robotState = ROBOT_STATE_IDLE;
    g_debugMode  = DEBUG_MODE_OFF;
    LED_ShowMode(g_selectedMode);
    PRINTF("Robot IDLE\r\n");
}

void Robot_HandleButton2(void)
{
    static bool s_lastState = false;
    bool current    = Button2_IsPressed();
    bool risingEdge = current && !s_lastState;
    s_lastState     = current;

    if (!risingEdge) return;
    if (g_robotState != ROBOT_STATE_IDLE) return;

    g_selectedMode = (g_selectedMode + 1U) % ROBOT_MODE_TOTAL;
    LED_ShowMode(g_selectedMode);

    if (g_selectedMode == ROBOT_MODE_DEBUG) {
        PRINTF("Mode: DEBUG\r\n");
    } else {
        const run_mode_t *m = &k_steeringModes[g_selectedMode];
        PRINTF("Mode: %s | slow=%d fast=%d | kp=%.2f ki=%.3f kd=%.3f | kpF=%.2f kdF=%.3f\r\n",
               m->name, (int)m->speedNormal, (int)m->speedFast,
               m->kp, m->ki, m->kd, m->kpFast, m->kdFast);
    }
}

void Robot_Run(void)
{
    switch (g_robotState)
    {
        /* ------------------------------------------------------------------ */
        case ROBOT_STATE_IDLE:
        {
            Motors_SetSpeeds(0, 0);
            Servo_SetAngle(0);
            Light_Set(false);
            LED_ShowMode(g_selectedMode);
            break;
        }

        /* ------------------------------------------------------------------ */
        case ROBOT_STATE_START_RUNNING:
        {
            const run_mode_t *m = &k_steeringModes[g_selectedMode];
            Motors_SetSpeeds(m->speedNormal, m->speedNormal);
            g_robotState = ROBOT_STATE_RUNNING;
            break;
        }

        /* ------------------------------------------------------------------ */
        case ROBOT_STATE_RUNNING:
        {
            Light_Set(true);
            if (!Steering_Update(true)) break;

            uint32_t elapsed = Tick_GetSeconds() - g_startTimestampS;
            if (elapsed >= STOP_AFTER_START_S) {
                SensorBoard_ClearLineFlag();
                g_robotState = ROBOT_STATE_ARMING;
                PRINTF("Stop-on-line ARMED\r\n");
            }
            break;
        }

        /* ------------------------------------------------------------------ */
        case ROBOT_STATE_ARMING:
        {
            Light_Set(true);
            if (!Steering_Update(true)) break;

            static bool s_lineCleared = false;

            uint16_t dist     = 0U;
            bool     lineFlag = false;
            if (!SensorBoard_ReadAll(&dist, &lineFlag)) break;

            if (!s_lineCleared) {
                /* 1: wait clearing the lineFlag */
                if (!lineFlag) {
                    s_lineCleared = true;
                    PRINTF("Line cleared – watching for stop line\r\n");
                }
            } else {
                /* 2: detect the final line crossing */
                if (lineFlag) {
                    PRINTF("Stop line detected – halting\r\n");
                    g_robotState  = ROBOT_STATE_STOPPING;
                    s_lineCleared = false;  
                }
            }
            break;
        }

        /* ------------------------------------------------------------------ */
        case ROBOT_STATE_STOPPING:
        {
            LED_SetRGB(1U, 1U, 0U);
            Light_Set(true);
            Motors_SetSpeeds(MOTOR_SPEED_MOUSER_LAP, MOTOR_SPEED_MOUSER_LAP);
            if (!Steering_Update(false)) break;

            uint16_t dist     = 0U;
            bool     lineFlag = false;
            if (!SensorBoard_ReadAll(&dist, &lineFlag)) break;

            static uint8_t  s_closeCount = 0U;
            static uint16_t s_firstDist  = 0U;
            static uint16_t s_prevDist   = 0U;

                if (dist < DIST_NOISE_FLOOR_MM) {
                    /* Too close or noise — reset */
                    s_closeCount = 0U;
                    s_firstDist  = 0U;
                    s_prevDist   = dist;
                    break;
                }

                if (s_closeCount == 0U && dist < DIST_INITIAL_DETECT_MM) {
                    s_firstDist  = dist;
                    s_closeCount = 1U;
                } else if (dist < s_firstDist && dist < DIST_APPROACH_MM) {
                    /* Count only distinct readings to filter sensor jitter */
                    if (dist != s_prevDist) s_closeCount++;
                    if (s_closeCount >= DIST_STOP_COUNT) {
                        Motors_SetSpeeds(0, 0);
                        Servo_SetAngle(0);
                        s_closeCount = 0U;
                        s_firstDist  = 0U;
                        g_robotState = ROBOT_STATE_STOPPED;
                    }
                } else if (dist > DIST_RESET_MM) {
                    s_closeCount = 0U;
                    s_firstDist  = 0U;
                }

            s_prevDist = dist;
            break;
        }

        /* ------------------------------------------------------------------ */
        case ROBOT_STATE_STOPPED:
        {
            Servo_SetAngle(0);
            SensorBoard_ClearLineFlag();
            Light_Set(false);
            LED_Green();
            break;
        }

        /* ------------------------------------------------------------------ */
        case ROBOT_STATE_DEBUG:
        {
            Motors_SetSpeeds(0, 0);

            switch (g_debugMode)
            {
                case DEBUG_MODE_CAMERA:
                {
                    static tsl1401_line_data_t s_dbgPrevData = {
                        .leftEdgePosition  = 0,
                        .rightEdgePosition = 0,
                        .centerPosition    = TSL1401_PIXEL_COUNT / 2U,
                        .leftEdgeValid     = false,
                        .rightEdgeValid    = false,
                        .lineDetected      = false,
                    };
                    Light_Set(true);
                    if (TSL1401_GetAcquisitionCount() <= 1) break;

                    uint32_t pixelData[TSL1401_PIXEL_COUNT];
                    TSL1401_GetPixelData(pixelData, TSL1401_PIXEL_COUNT);

                    tsl1401_line_data_t lineData;
                    TSL1401_ProcessImage(pixelData, &lineData, &s_dbgPrevData, true);
                    TSL1401_ResetCounter();
                    s_dbgPrevData = lineData;
                    break;
                }

                case DEBUG_MODE_SENSORS:
                {
                    Light_Set(false);
                    uint16_t dist     = 0U;
                    bool     lineFlag = false;
                    while (!SensorBoard_ReadAll(&dist, &lineFlag));
                    PRINTF("DIST: %u mm | LINE: %u\r\n", dist, (unsigned)lineFlag);
                    break;
                }

                case DEBUG_MODE_SERVO:
                case DEBUG_MODE_SERVO_QUIET:
                    Light_Set(true);
                    Steering_DebugServo(g_debugMode == DEBUG_MODE_SERVO);
                    break;

                case DEBUG_MODE_CALIBRATE:
                    Light_Set(true);
                    TSL1401_Calibrate();
                    break;

                default:
                    break;
            }
            break;
        }
    }
}
