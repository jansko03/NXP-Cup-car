/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   tsl1401_image.c
 * @brief  TSL1401 processing image pipeline.
 *
 *
 * @author Ján Skovajsa
 * @date   15.11.2025
 */

#include "tsl1401_image.h"
#include "fsl_debug_console.h"
#include <string.h>
#include <math.h>
#include <stdbool.h>

/*******************************************************************************
 * Processing Thresholds
 ******************************************************************************/

#define TSL1401_LINE_DIP_THRESHOLD      500U
#define TSL1401_THRESHOLD_HEADROOM      200U
#define TSL1401_EDGE_SEARCH_RADIUS      10
#define TSL1401_WALL_RADIUS             55
#define TSL1401_MIN_EDGE_SEPARATION     50
#define TSL1401_DISTANCE_PENALTY        0.2f
#define TSL1401_CENTRE_CLAMP_MAX        200
#define TSL1401_CENTRE_CLAMP_NEG        -72
#define TSL1401_CALIBRATE_SAMPLES       10U

/*******************************************************************************
 * Calibration Data
 ******************************************************************************/

static const float g_calibrationMap[TSL1401_PIXEL_COUNT] = {

        2.34f, 2.31f, 2.28f, 2.20f, 2.15f, 2.11f, 2.03f, 2.00f,
        1.94f, 1.88f, 1.84f, 1.79f, 1.72f, 1.65f, 1.61f, 1.54f,
        1.48f, 1.44f, 1.41f, 1.40f, 1.37f, 1.30f, 1.28f, 1.26f,
        1.22f, 1.18f, 1.15f, 1.13f, 1.09f, 1.05f, 1.02f, 0.98f,
        0.96f, 0.95f, 0.92f, 0.91f, 0.88f, 0.86f, 0.85f, 0.82f,
        0.81f, 0.79f, 0.77f, 0.75f, 0.75f, 0.73f, 0.71f, 0.69f,
        0.68f, 0.67f, 0.65f, 0.65f, 0.65f, 0.64f, 0.63f, 0.62f,
        0.62f, 0.62f, 0.61f, 0.62f, 0.62f, 0.61f, 0.62f, 0.64f,
        0.64f, 0.66f, 0.62f, 0.62f, 0.63f, 0.62f, 0.63f, 0.62f,
        0.64f, 0.66f, 0.66f, 0.67f, 0.69f, 0.69f, 0.71f, 0.72f,
        0.74f, 0.75f, 0.77f, 0.78f, 0.79f, 0.81f, 0.84f, 0.85f,
        0.87f, 0.90f, 0.91f, 0.93f, 0.96f, 1.00f, 1.01f, 1.06f,
        1.08f, 1.11f, 1.14f, 1.17f, 1.21f, 1.23f, 1.31f, 1.29f,
        1.33f, 1.38f, 1.40f, 1.45f, 1.49f, 1.53f, 1.62f, 1.61f,
        1.67f, 1.76f, 1.81f, 1.87f, 1.94f, 2.01f, 2.07f, 2.13f,
        2.20f, 2.29f, 2.37f, 2.44f, 2.52f, 2.62f, 2.70f, 2.74f,

};

/*******************************************************************************
 * Private Variables
 ******************************************************************************/

static uint32_t g_smoothedData[TSL1401_PIXEL_COUNT];
static bool     g_compensationEnabled = true;

/*******************************************************************************
 * Median Helper
 ******************************************************************************/

/* Return median of 8 uint32 values (average of middle two) */
static uint32_t TSL1401_Median8(uint32_t a, uint32_t b, uint32_t c, uint32_t d,
                                 uint32_t e, uint32_t f, uint32_t g, uint32_t h)
{
    uint32_t arr[8] = {a,b,c,d,e,f,g,h};
    for (int i = 0; i < 7; i++) {
        for (int j = i+1; j < 8; j++) {
            if (arr[i] > arr[j]) {
                uint32_t t = arr[i];
                arr[i] = arr[j];
                arr[j] = t;
            }
        }
    }
    return (arr[3] + arr[4]) / 2;
}

/*******************************************************************************
 * Filter Pipeline
 ******************************************************************************/

/* Apply calibration scaling then 8-tap median filter into g_smoothedData */
static void TSL1401_CompensateAndFilter(const uint32_t *rawData, bool enablePrint)
{
    uint32_t comp[TSL1401_PIXEL_COUNT];

    for (int i = 0; i < TSL1401_PIXEL_COUNT; i++)
    {
        comp[i] = g_compensationEnabled
                  ? (uint32_t)(rawData[i] * g_calibrationMap[i])
                  : rawData[i];
    }

    for (int i = 4; i < TSL1401_PIXEL_COUNT - 4; i++)
    {
        g_smoothedData[i] = TSL1401_Median8(
            comp[i - 4], comp[i - 3], comp[i - 2], comp[i - 1],
            comp[i + 0], comp[i + 1], comp[i + 2], comp[i + 3]
        );
    }

    /* Fill borders from nearest valid output */
    g_smoothedData[0] = g_smoothedData[1] = g_smoothedData[2] = g_smoothedData[3] = g_smoothedData[4];
    g_smoothedData[TSL1401_PIXEL_COUNT - 4] =
    g_smoothedData[TSL1401_PIXEL_COUNT - 3] =
    g_smoothedData[TSL1401_PIXEL_COUNT - 2] =
    g_smoothedData[TSL1401_PIXEL_COUNT - 1] = g_smoothedData[TSL1401_PIXEL_COUNT - 5];

    if (enablePrint)
    {
        for (uint32_t i = 0; i < TSL1401_PIXEL_COUNT; i++)
        {
            PRINTF("Pixel[%3d]: %c%d\r\n",  i, ' ', (int32_t)rawData[i]);
            PRINTF("Pixel2[%3d]: %c%d\r\n", i, ' ', (int32_t)comp[i]);
        }
    }
}


/*******************************************************************************
 * Edge Detection
 *
 * All helpers below are static (file-scope only) — they are implementation
 * details of TSL1401_FindEdges and do not need to appear in the header.
 ******************************************************************************/

/* Returns false and skips detection if the frame is too dark or has no dip. */
static bool TSL1401_CheckSignalQuality(uint32_t *outThreshold)
{
    uint32_t sum = 0;
    for (int i = 0; i < TSL1401_PIXEL_COUNT; i++)
        sum += g_smoothedData[i];

    uint32_t avg = sum / TSL1401_PIXEL_COUNT;
    if (avg < TSL1401_LINE_DIP_THRESHOLD)
        return false;

    uint32_t threshold = avg - TSL1401_THRESHOLD_HEADROOM;

    for (int i = 0; i < TSL1401_PIXEL_COUNT; i++)
    {
        if (g_smoothedData[i] < threshold)
        {
            *outThreshold = threshold;
            return true;
        }
    }
    return false;
}

/* Sets the pixel-index search window for each edge based on the previous frame's tracking state. */
static void TSL1401_ComputeSearchWindows(const tsl1401_line_data_t *prev,
                                          int32_t edgeSearchRadius, int32_t wallRadius,
                                          int *leftStart, int *leftEnd,
                                          int *rightStart, int *rightEnd)
{
    bool bothLost = (!prev->leftEdgeValid && !prev->rightEdgeValid);

    if (bothLost && prev->bothLostFrames >= 2)
    {
        *leftStart  = 1;
        *leftEnd    = TSL1401_PIXEL_COUNT / 2 - 1;
        *rightStart = TSL1401_PIXEL_COUNT / 2;
        *rightEnd   = TSL1401_PIXEL_COUNT - 2;
    }
    else
    {
        if (prev->leftEdgeValid)
        {
            *leftStart = (int)prev->leftEdgePosition - edgeSearchRadius;
            *leftEnd   = (int)prev->leftEdgePosition + edgeSearchRadius;
        }
        else
        {
            *leftStart = 1;
            *leftEnd   = wallRadius;
        }

        if (prev->rightEdgeValid)
        {
            *rightStart = (int)prev->rightEdgePosition - edgeSearchRadius;
            *rightEnd   = (int)prev->rightEdgePosition + edgeSearchRadius;
        }
        else
        {
            *rightStart = TSL1401_PIXEL_COUNT - 1 - wallRadius;
            *rightEnd   = TSL1401_PIXEL_COUNT - 2;
        }
    }

    if (*leftStart  < 1)                        *leftStart  = 1;
    if (*leftEnd    >= TSL1401_PIXEL_COUNT - 1) *leftEnd    = TSL1401_PIXEL_COUNT - 2;
    if (*rightStart < 1)                        *rightStart = 1;
    if (*rightEnd   >= TSL1401_PIXEL_COUNT - 1) *rightEnd   = TSL1401_PIXEL_COUNT - 2;
}

/* Finds the lowest-cost pixel below threshold in [rangeStart, rangeEnd]; returns -1 if none found. */
static int TSL1401_SearchEdge(int rangeStart, int rangeEnd,
                               uint32_t threshold, int anchor, float distancePenalty)
{
    int     bestIndex = -1;
    int32_t bestPrice = INT32_MAX;

    for (int i = rangeStart; i <= rangeEnd; i++)
    {
        if (g_smoothedData[i] < threshold)
        {
            int32_t price = (int32_t)g_smoothedData[i]
                            + (int32_t)(distancePenalty * abs(i - anchor));
            if (price < bestPrice)
            {
                bestPrice = price;
                bestIndex = i;
            }
        }
    }
    return bestIndex;
}

/* Drops one candidate edge when both are found but are closer than minEdgeSeparation pixels. */
static void TSL1401_ResolveEdgeConflict(const tsl1401_line_data_t *prev,
                                         int32_t minEdgeSeparation,
                                         int *bestLeft, int *bestRight)
{
    if (*bestLeft < 0 || *bestRight < 0)
        return;

    if ((*bestRight - *bestLeft) < minEdgeSeparation)
    {
        if (prev->leftEdgeValid)          *bestRight = -1;
        else if (prev->rightEdgeValid)    *bestLeft  = -1;
        else if (*bestLeft <= *bestRight) *bestRight = -1;
        else                              *bestLeft  = -1;
    }
}

/* Advances the reacquire-frame counter and resets it once both edges are re-locked. */
static void TSL1401_UpdateReacquireFrames(const tsl1401_line_data_t *prev,
                                           tsl1401_line_data_t *lineData,
                                           bool bothLost)
{
    if (bothLost)
    {
        lineData->reacquireFrames = 0;
    }
    else if (prev->reacquireFrames > 0 && lineData->leftEdgeValid && lineData->rightEdgeValid)
    {
        lineData->reacquireFrames = 0;
    }
    else if (prev->reacquireFrames > 0)
    {
        lineData->reacquireFrames = (prev->reacquireFrames < 65535U)
                                    ? prev->reacquireFrames + 1U : 65535U;
    }
    else if (prev->bothLostFrames >= 2U && (!prev->leftEdgeValid || !prev->rightEdgeValid))
    {
        lineData->reacquireFrames = 1;
    }
    else
    {
        lineData->reacquireFrames = 0;
    }
}

static void TSL1401_FindEdges(const tsl1401_line_data_t *prev,
                               tsl1401_line_data_t       *lineData,
                               bool                       enablePrint)
{
    uint32_t threshold;
    if (!TSL1401_CheckSignalQuality(&threshold))
        return;

    const int32_t edgeSearchRadius  = TSL1401_EDGE_SEARCH_RADIUS;
    const int32_t wallRadius        = TSL1401_WALL_RADIUS;
    const int32_t minEdgeSeparation = TSL1401_MIN_EDGE_SEPARATION;
    const float   distancePenalty   = TSL1401_DISTANCE_PENALTY;

    bool bothLost = (!prev->leftEdgeValid && !prev->rightEdgeValid);

    int leftStart, leftEnd, rightStart, rightEnd;
    TSL1401_ComputeSearchWindows(prev, edgeSearchRadius, wallRadius,
                                 &leftStart, &leftEnd, &rightStart, &rightEnd);

    int leftAnchor  = prev->leftEdgeValid  ? (int)prev->leftEdgePosition : leftStart;
    int rightAnchor = prev->rightEdgeValid ? (int)prev->rightEdgePosition : rightEnd;

    int bestLeft  = TSL1401_SearchEdge(leftStart,  leftEnd,  threshold, leftAnchor,  distancePenalty);
    int bestRight = TSL1401_SearchEdge(rightStart, rightEnd, threshold, rightAnchor, distancePenalty);

    TSL1401_ResolveEdgeConflict(prev, minEdgeSeparation, &bestLeft, &bestRight);

    if (enablePrint)
    {
        for (uint32_t i = 0; i < TSL1401_PIXEL_COUNT; i++)
        {
            int32_t display = 0;
            if (g_smoothedData[i] < threshold)
            {
                int32_t leftPrice  = (int32_t)g_smoothedData[i] + (int32_t)(distancePenalty * abs((int)i - leftAnchor));
                int32_t rightPrice = (int32_t)g_smoothedData[i] + (int32_t)(distancePenalty * abs((int)i - rightAnchor));
                int32_t price      = (i < TSL1401_PIXEL_COUNT / 2) ? leftPrice : rightPrice;
                display = (int32_t)threshold - price;
                if (display < 0) display = 0;
            }
            PRINTF("Pixel3[%3d]: %c%d\r\n", i, ' ', display);
        }
        PRINTF("==========================\r\n");
    }

    if (bestLeft > 1)
    {
        lineData->leftEdgePosition = (uint8_t)bestLeft;
        lineData->leftEdgeValid    = true;
    }

    if (bestRight >= 0 && bestRight < (int)(TSL1401_PIXEL_COUNT - 1))
    {
        lineData->rightEdgePosition = (uint8_t)bestRight;
        lineData->rightEdgeValid    = true;
    }

    TSL1401_UpdateReacquireFrames(prev, lineData, bothLost);
}

/*******************************************************************************
 * Centre Estimation
 ******************************************************************************/

/* Estimate line centre from whichever edge(s) were found this frame */
static void TSL1401_EstimateCenter(tsl1401_line_data_t *lineData)
{
    const uint8_t centre = TSL1401_PIXEL_COUNT / 2U;

    if (lineData->leftEdgeValid && lineData->rightEdgeValid)
    {
        lineData->centerPosition = (lineData->leftEdgePosition +
                                    lineData->rightEdgePosition) / 2;
        lineData->lineDetected   = true;
    }
    else if (lineData->leftEdgeValid)
    {
        int32_t val = (int32_t)((lineData->leftEdgePosition + TSL1401_PIXEL_COUNT) / 2U);
        if (val > TSL1401_CENTRE_CLAMP_MAX) val = TSL1401_CENTRE_CLAMP_MAX;
        lineData->centerPosition = val < centre ? centre : val;
        lineData->lineDetected = true;
    }
    else if (lineData->rightEdgeValid)
    {
        int32_t val = (int32_t)(lineData->rightEdgePosition / 2U);
        if (val < TSL1401_CENTRE_CLAMP_NEG) val = TSL1401_CENTRE_CLAMP_NEG;
        lineData->centerPosition = val > centre ? centre : val;
        lineData->lineDetected = true;
    }
}

/*******************************************************************************
 * Public API
 ******************************************************************************/

bool TSL1401_ProcessImage(const uint32_t           *rawData,
                           tsl1401_line_data_t       *lineData,
                           const tsl1401_line_data_t *prev,
                           bool                       enablePrint)
{
    if (rawData == NULL || lineData == NULL || prev == NULL)
        return false;

    lineData->leftEdgePosition  = 0;
    lineData->rightEdgePosition = 0;
    lineData->centerPosition    = 0;
    lineData->leftEdgeValid     = false;
    lineData->rightEdgeValid    = false;
    lineData->lineDetected      = false;

    lineData->bothLostFrames = (!prev->leftEdgeValid && !prev->rightEdgeValid)
                               ? (prev->bothLostFrames < 255 ? prev->bothLostFrames + 1 : 255)
                               : 0;

    TSL1401_CompensateAndFilter(rawData, enablePrint);
    TSL1401_FindEdges(prev, lineData, enablePrint);
    TSL1401_EstimateCenter(lineData);

    if (enablePrint)
    {
        PRINTF("SERVO: %d | CENTER: %d | L: %d R: %d\r\n",
               (int32_t)0,
               lineData->centerPosition,
               lineData->leftEdgePosition,
               lineData->rightEdgePosition);
    }

    return true;
}

void TSL1401_Calibrate(void)
{
    uint32_t calibrationBuffer[TSL1401_CALIBRATE_SAMPLES][TSL1401_PIXEL_COUNT];

    PRINTF("\r\nStarting calibration (point at white surface)...\r\n");

    for (uint32_t i = 0; i < TSL1401_CALIBRATE_SAMPLES; i++)
    {
        TSL1401_ResetCounter();
        while (!TSL1401_IsDataReady());
        TSL1401_GetPixelData(calibrationBuffer[i], TSL1401_PIXEL_COUNT);
        PRINTF(".");
    }

    float pixelAverages[TSL1401_PIXEL_COUNT];
    /* 2000 is the desired normalized output level*/
    const float calibrationTarget = 2000.0f;

    for (uint32_t pixel = 0; pixel < TSL1401_PIXEL_COUNT; pixel++)
    {
        uint64_t sum = 0;
        for (uint32_t sample = 0; sample < TSL1401_CALIBRATE_SAMPLES; sample++)
            sum += calibrationBuffer[sample][pixel];
        pixelAverages[pixel] = (float)sum / (float)TSL1401_CALIBRATE_SAMPLES;
    }

    PRINTF("\r\nCalibration complete. Total average: %.2f\r\n", calibrationTarget);
    PRINTF("Compensation factors:\r\n");

    for (uint32_t pixel = 0; pixel < TSL1401_PIXEL_COUNT; pixel++)
    {
        float factor = (pixelAverages[pixel] > 0.0f) ?
                      calibrationTarget / pixelAverages[pixel] : 1.0f;
        PRINTF("%.2ff, ", factor);
        if ((pixel + 1) % 8 == 0) PRINTF("\r\n");
    }

    PRINTF("\r\n");
}
