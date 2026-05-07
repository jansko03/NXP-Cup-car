/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   sensor_board.c
 * @brief  SPI external sensor board driver implementation.
 *
 *
 * @author Ján Skovajsa
 * @date   26.03.2026
 */

#include "sensor_board.h"
#include "fsl_spi.h"
#include "fsl_clock.h"
#include "fsl_debug_console.h"
#include <stdbool.h>

/*******************************************************************************
 * Configuration
 ******************************************************************************/

#define SB_SPI                      SPI0
#define SB_SYNC_IDX                 0U
#define SB_DISTL_IDX                1U
#define SB_DISTH_IDX                2U
#define SB_STATUS_IDX               3U
#define SB_CRC_IDX                  4U
#define SB_CMD_NOP                  0x00U
#define SB_CMD_CLEAR_LINE_FLAG      0xAAU

/*******************************************************************************
 * Module-level state
 ******************************************************************************/

static uint8_t s_txBuffer[SENSOR_BOARD_BUFFER_SIZE];
static uint8_t s_rxBuffer[SENSOR_BOARD_BUFFER_SIZE];

/*******************************************************************************
 * Private helpers
 ******************************************************************************/

/* Blocking single-byte SPI exchange and returns received byte */
static uint8_t TransferByte(uint8_t tx)
{
    uint8_t rx = 0U;
    spi_transfer_t xfer = {
        .txData   = &tx,
        .rxData   = &rx,
        .dataSize = 1U,
    };
    SPI_MasterTransferBlocking(SB_SPI, &xfer);
    return rx;
}

/* Re-align the SPI frame by polling until sync byte appears */
static bool Resync(void)
{
    for (uint8_t i = 0U; i < SENSOR_BOARD_MAX_RESYNC; i++)
    {
        if (TransferByte(SB_CMD_NOP) == SENSOR_BOARD_SYNC_BYTE)
        {
            uint8_t tmp_tx[SENSOR_BOARD_BUFFER_SIZE - 1U] = {0};
            uint8_t tmp_rx[SENSOR_BOARD_BUFFER_SIZE - 1U] = {0};
            spi_transfer_t xfer = {
                .txData   = tmp_tx,
                .rxData   = tmp_rx,
                .dataSize = SENSOR_BOARD_BUFFER_SIZE - 1U,
            };
            SPI_MasterTransferBlocking(SB_SPI, &xfer);
            PRINTF("SensorBoard: resynced after %u byte(s)\r\n", i + 1U);
            return true;
        }
    }
    PRINTF("SensorBoard: resync failed\r\n");
    return false;
}

/* Transfer one full 5-byte frame and verify sync + checksum */
static bool TransferAndValidate(void)
{
    spi_transfer_t xfer = {
        .txData   = s_txBuffer,
        .rxData   = s_rxBuffer,
        .dataSize = SENSOR_BOARD_BUFFER_SIZE,
    };

    if (SPI_MasterTransferBlocking(SB_SPI, &xfer) != kStatus_Success)
    {
        PRINTF("SensorBoard: SPI transfer failed\r\n");
        return false;
    }

    if (s_rxBuffer[SB_SYNC_IDX] != SENSOR_BOARD_SYNC_BYTE)
    {
        PRINTF("SensorBoard: frame slip (sync=0x%02X), resyncing...\r\n",
               s_rxBuffer[SB_SYNC_IDX]);

        if (!Resync()) return false;

        /* Resync() drained the tail of the misaligned frame, so the slave is
           now at a fresh frame boundary, this retry should be clean. */
        if (SPI_MasterTransferBlocking(SB_SPI, &xfer) != kStatus_Success)
            return false;

        if (s_rxBuffer[SB_SYNC_IDX] != SENSOR_BOARD_SYNC_BYTE)
        {
            PRINTF("SensorBoard: resync transfer still misaligned\r\n");
            return false;
        }
    }

    uint8_t checksum = s_rxBuffer[SB_DISTL_IDX]
                     ^ s_rxBuffer[SB_DISTH_IDX]
                     ^ s_rxBuffer[SB_STATUS_IDX];

    if (checksum != s_rxBuffer[SB_CRC_IDX])
    {
        PRINTF("SensorBoard: checksum mismatch (got 0x%02X, expected 0x%02X)\r\n",
               s_rxBuffer[SB_CRC_IDX], checksum);
        return false;
    }

    /* Clear any pending command. */
    s_txBuffer[0] = SB_CMD_NOP;
    return true;
}

/*******************************************************************************
 * API
 ******************************************************************************/

void SensorBoard_Init(void)
{
    spi_master_config_t config;
    SPI_MasterGetDefaultConfig(&config);
    config.baudRate_Bps = SENSOR_BOARD_SPI_BAUDRATE;
    config.polarity     = kSPI_ClockPolarityActiveHigh;
    config.phase        = kSPI_ClockPhaseFirstEdge;

    SPI_MasterInit(SB_SPI, &config, CLOCK_GetFreq(kCLOCK_BusClk));
    SensorBoard_ClearLineFlag();
}

bool SensorBoard_ClearLineFlag(void)
{
    /* Latch command, it is sent on the next TransferAndValidate call,
       which resets s_txBuffer[0] back to NOP on completion. */
    s_txBuffer[0] = SB_CMD_CLEAR_LINE_FLAG;
    return true;
}

bool SensorBoard_ReadAll(uint16_t *distance, bool *lineDetected)
{
    if (!TransferAndValidate()) return false;

    *distance     = (uint16_t)(s_rxBuffer[SB_DISTL_IDX]
                             | ((uint16_t)s_rxBuffer[SB_DISTH_IDX] << 8));
    *lineDetected = (s_rxBuffer[SB_STATUS_IDX] != 0U);
    return true;
}
