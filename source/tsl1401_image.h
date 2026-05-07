/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   tsl1401_image.h
 * @brief  TSL1401 processing image pipeline interface.
 *
 *
 * @author Ján Skovajsa
 * @date   15.11.2025
 */

#ifndef TSL1401_IMAGE_H_
#define TSL1401_IMAGE_H_

#include "tsl1401_hw.h"

/** @brief Line detection results for one processed frame. */
typedef struct {
    uint32_t leftEdgePosition;    /**< Left edge pixel index (0–127) */
    uint32_t rightEdgePosition;   /**< Right edge pixel index (0–127) */
    int32_t  centerPosition;      /**< Estimated line centre pixel */
    bool     leftEdgeValid;       /**< True when a left edge was found */
    bool     rightEdgeValid;      /**< True when a right edge was found */
    bool     lineDetected;        /**< True when at least one edge produced a valid centre */
    uint8_t  bothLostFrames;      /**< Consecutive frames with both edges lost */
    uint16_t reacquireFrames;     /**< Frames spent in reacquire state after a both-lost event */
} tsl1401_line_data_t;

/**
 * @brief Process one raw frame: filter, detect edges, estimate centre.
 * @param rawData      Raw pixel values from TSL1401_GetPixelData.
 * @param lineData     Output: detected edges and centre position.
 * @param prev         Previous frame's result (used for tracked-edge search).
 * @param enablePrint  If true, prints pixel/edge data to the console.
 * @return true on success; false if any pointer argument is NULL.
 */
bool TSL1401_ProcessImage(const uint32_t            *rawData,
                          tsl1401_line_data_t        *lineData,
                          const tsl1401_line_data_t  *prev,
                          bool                        enablePrint);

/**
 * @brief Capture 10 frames on a uniform white surface and print compensation factors.
 *
 * Point the sensor at a white surface before calling. Output is printed to
 * the debug console so the calibration table in tsl1401_image.c can be updated.
 */
void TSL1401_Calibrate(void);

#endif /* TSL1401_IMAGE_H_ */
