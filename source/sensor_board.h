/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   sensor_board.h
 * @brief  SPI external sensor board driver interface.
 *
 *
 * @author Ján Skovajsa
 * @date   26.03.2026
 */

#ifndef SENSOR_BOARD_H_
#define SENSOR_BOARD_H_

#include <stdint.h>
#include <stdbool.h>

/*******************************************************************************
 * Configuration
 ******************************************************************************/

#define SENSOR_BOARD_SPI_BAUDRATE   500000U
#define SENSOR_BOARD_BUFFER_SIZE    5U
#define SENSOR_BOARD_SYNC_BYTE      0xABU
#define SENSOR_BOARD_MAX_RESYNC     8U

/*******************************************************************************
 * API
 ******************************************************************************/

/** @brief Initialise the SPI peripheral and send an initial clear-line-flag command. */
void SensorBoard_Init(void);

/**
 * @brief Queue a clear-line-flag command for the next SPI transfer.
 * @return Always true (command is latched and sent on the next ReadAll/ReadDistance call).
 */
bool SensorBoard_ClearLineFlag(void);

/**
 * @brief Read distance and line flag in one SPI transaction.
 * @param distance      Output: distance in mm.
 * @param lineDetected  Output: true if a line crossing is flagged.
 * @return true on a valid, checksum-verified frame and false on comm error.
 */
bool SensorBoard_ReadAll(uint16_t *distance, bool *lineDetected);

#endif /* SENSOR_BOARD_H_ */
