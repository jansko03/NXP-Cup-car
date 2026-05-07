/**
 *         NXP FRDM-KL27Z line-following robot firmware.
 *
 * @file   tsl1401_hw.c
 * @brief  TSL1401 linear sensor ADC/DMA/TPM/LPTMR driver.
 *
 *
 * @author Ján Skovajsa
 * @date   05.11.2025
 */

#include "tsl1401_hw.h"
#include "fsl_debug_console.h"
#include "fsl_common.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_dma.h"
#include "fsl_dmamux.h"
#include "board.h"
#include "fsl_adc16.h"
#include "fsl_tpm.h"
#include "fsl_lptmr.h"
#include <string.h>

/*******************************************************************************
 * Hardware Configuration
 ******************************************************************************/

#define TSL1401_ADC_BASE             ADC0
#define TSL1401_ADC_CHANNEL_GROUP    0U
#define TSL1401_ADC_CHANNEL          1U
#define TSL1401_ADC_RESULT_ADDR      ((uint32_t)(&ADC0->R[0]))

#define TSL1401_DMA_BASEADDR         DMA0
#define TSL1401_DMAMUX_BASEADDR      DMAMUX0
#define TSL1401_DMA_CHANNEL          0
#define TSL1401_DMA_REQUEST          kDmaRequestMux0ADC0
#define TSL1401_DMA_IRQn             DMA0_IRQn

#define TSL1401_TPM_BASE             TPM1
#define TSL1401_CLK_CHANNEL          1U
#define TSL1401_TPM_PRESCALE         kTPM_Prescale_Divide_8
#define TPM1_SOURCE_CLOCK            CLOCK_GetFreq(kCLOCK_McgIrc48MClk)
#define TSL1401_TPM_IRQn             TPM1_IRQn

#define TSL1401_LPTMR_BASE           LPTMR0
#define TSL1401_LPTMR_IRQn           LPTMR0_IRQn

#define TSL1401_SI_GPIO_PORT         GPIOA
#define TSL1401_SI_GPIO_PIN          12U

/*******************************************************************************
 * Private Variables
 ******************************************************************************/

static uint32_t g_pixelBuffer[TSL1401_PIXEL_COUNT];
static dma_transfer_config_t g_dmaTransferConfig;
static dma_handle_t g_dmaHandle;

static volatile uint32_t g_acquisitionCounter = 0U;
static volatile bool g_firstClockPulse = true;

/*******************************************************************************
 * Interrupt Handlers
 ******************************************************************************/

/* DMA complete: disable ADC trigger, increment frame counter */
void DMA0_IRQHandler(void)
{
    SIM->SOPT7 &= ~(SIM_SOPT7_ADC0ALTTRGEN(1) | SIM_SOPT7_ADC0TRGSEL(9));
    DMA_ClearChannelStatusFlags(TSL1401_DMA_BASEADDR, TSL1401_DMA_CHANNEL,
                                kDMA_TransactionsDoneFlag);
    g_acquisitionCounter++;
    SDK_ISR_EXIT_BARRIER;
}

/* Integration period end: rearm DMA, enable SI-pulse via TPM interrupt */
void LPTMR0_IRQHandler(void)
{
    LPTMR_ClearStatusFlags(TSL1401_LPTMR_BASE, kLPTMR_TimerCompareFlag);

    DMA_PrepareTransfer(&g_dmaTransferConfig,
                        (void *)TSL1401_ADC_RESULT_ADDR, sizeof(uint32_t),
                        (void *)g_pixelBuffer, sizeof(uint32_t),
                        sizeof(g_pixelBuffer), kDMA_PeripheralToMemory);
    DMA_SetTransferConfig(TSL1401_DMA_BASEADDR, TSL1401_DMA_CHANNEL,
                         &g_dmaTransferConfig);
    DMA_StartTransfer(&g_dmaHandle);

    TPM1->STATUS = TPM_STATUS_CH1F_MASK;
    TPM_EnableInterrupts(TSL1401_TPM_BASE, kTPM_Chnl1InterruptEnable);

    SDK_ISR_EXIT_BARRIER;
}

/* TPM compare: generate SI two-pulse sequence and re-enable ADC trigger */
void TPM1_IRQHandler(void)
{
    if (TPM_GetStatusFlags(TSL1401_TPM_BASE) & kTPM_Chnl1Flag)
    {
        __disable_irq();

        if (g_firstClockPulse)
        {
            TSL1401_SI_GPIO_PORT->PSOR = (1U << TSL1401_SI_GPIO_PIN);
            TPM1->STATUS = TPM_STATUS_CH1F_MASK;
            g_firstClockPulse = false;
        }
        else
        {
            TSL1401_SI_GPIO_PORT->PCOR = (1U << TSL1401_SI_GPIO_PIN);
            g_firstClockPulse = true;
            TPM1->CONTROLS[TSL1401_CLK_CHANNEL].CnSC &= ~TPM_CnSC_CHIE_MASK;
            TPM1->STATUS = TPM_STATUS_CH1F_MASK;
            SIM->SOPT7 |= SIM_SOPT7_ADC0ALTTRGEN(1) | SIM_SOPT7_ADC0TRGSEL(9);
        }

        __enable_irq();
    }

    SDK_ISR_EXIT_BARRIER;
}

/*******************************************************************************
 * Private Init Functions
 ******************************************************************************/

/* Configures ADC0 for 12-bit hardware-triggered, DMA-driven conversion on channel 1. */
static void TSL1401_ADC_Init(void)
{
    adc16_config_t adcConfig;
    adc16_channel_config_t adcChannelConfig;

    ADC16_GetDefaultConfig(&adcConfig);
    adcConfig.resolution = kADC16_ResolutionSE12Bit;
    adcConfig.clockDivider = kADC16_ClockDivider1;
    adcConfig.enableHighSpeed = true;
    adcConfig.referenceVoltageSource = kADC16_ReferenceVoltageSourceValt;

    ADC16_Init(TSL1401_ADC_BASE, &adcConfig);
    ADC16_EnableHardwareTrigger(TSL1401_ADC_BASE, true);
    ADC16_EnableDMA(TSL1401_ADC_BASE, true);

    if (kStatus_Success == ADC16_DoAutoCalibration(TSL1401_ADC_BASE))
    {
        PRINTF("TSL1401: ADC calibration successful\r\n");
    }

    adcChannelConfig.channelNumber = TSL1401_ADC_CHANNEL;
    adcChannelConfig.enableInterruptOnConversionCompleted = false;
    adcChannelConfig.enableDifferentialConversion = false;
    ADC16_SetChannelConfig(TSL1401_ADC_BASE, TSL1401_ADC_CHANNEL_GROUP,
                          &adcChannelConfig);
}

/* Configures TPM1 to generate the 60 kHz CLK signal and enables SI pulse interrupts. */
static void TSL1401_TPM_Init(void)
{
    tpm_config_t tpmConfig;
    tpm_chnl_pwm_signal_param_t pwmParams;

    pwmParams.chnlNumber = (tpm_chnl_t)TSL1401_CLK_CHANNEL;
    pwmParams.level = kTPM_LowTrue;
    pwmParams.dutyCyclePercent = 50U;

    TPM_GetDefaultConfig(&tpmConfig);
    tpmConfig.prescale = TSL1401_TPM_PRESCALE;

    TPM_Init(TSL1401_TPM_BASE, &tpmConfig);
    TPM_SetupPwm(TSL1401_TPM_BASE, &pwmParams, 1U, kTPM_EdgeAlignedPwm,
                 TSL1401_CLK_FREQUENCY, TPM1_SOURCE_CLOCK);

    EnableIRQ(TSL1401_TPM_IRQn);
    NVIC_SetPriority(TSL1401_TPM_IRQn, 1);

    TPM_StartTimer(TSL1401_TPM_BASE, kTPM_SystemClock);
}

/* Configures LPTMR0 to fire every integration period (TSL1401_INTEGRATION_TIME_MS ms) to trigger a new frame. */
static void TSL1401_LPTMR_Init(void)
{
    lptmr_config_t lptmrConfig;

    LPTMR_GetDefaultConfig(&lptmrConfig);
    LPTMR_Init(TSL1401_LPTMR_BASE, &lptmrConfig);
    LPTMR_SetTimerPeriod(TSL1401_LPTMR_BASE, TSL1401_INTEGRATION_TIME_MS);
    LPTMR_EnableInterrupts(TSL1401_LPTMR_BASE, kLPTMR_TimerInterruptEnable);
    EnableIRQ(TSL1401_LPTMR_IRQn);
    LPTMR_StartTimer(TSL1401_LPTMR_BASE);
}

/* Configures DMA channel 0 to transfer ADC results into g_pixelBuffer, triggered by ADC0 conversions. */
static void TSL1401_DMA_Init(void)
{
    DMAMUX_Init(TSL1401_DMAMUX_BASEADDR);
    DMAMUX_SetSource(TSL1401_DMAMUX_BASEADDR, TSL1401_DMA_CHANNEL,
                     TSL1401_DMA_REQUEST);
    DMAMUX_EnableChannel(TSL1401_DMAMUX_BASEADDR, TSL1401_DMA_CHANNEL);

    DMA_Init(TSL1401_DMA_BASEADDR);
    DMA_CreateHandle(&g_dmaHandle, TSL1401_DMA_BASEADDR, TSL1401_DMA_CHANNEL);
    DMA_EnableCycleSteal(TSL1401_DMA_BASEADDR, TSL1401_DMA_CHANNEL, true);
    DMA_EnableInterrupts(TSL1401_DMA_BASEADDR, TSL1401_DMA_CHANNEL);

    EnableIRQ(TSL1401_DMA_IRQn);
    NVIC_SetPriority(TSL1401_DMA_IRQn, 2);

    DMA_PrepareTransfer(&g_dmaTransferConfig,
                        (void *)TSL1401_ADC_RESULT_ADDR, sizeof(uint32_t),
                        (void *)g_pixelBuffer, sizeof(uint32_t),
                        sizeof(g_pixelBuffer), kDMA_PeripheralToMemory);
    DMA_SetTransferConfig(TSL1401_DMA_BASEADDR, TSL1401_DMA_CHANNEL,
                         &g_dmaTransferConfig);
    DMA_StartTransfer(&g_dmaHandle);
}

/*******************************************************************************
 * Public API
 ******************************************************************************/

void TSL1401_Init(void)
{
    PRINTF("\r\nTSL1401 Linear Image Sensor Initialization\r\n");

    TSL1401_ADC_Init();
    TSL1401_DMA_Init();
    TSL1401_TPM_Init();
    TSL1401_LPTMR_Init();

    PRINTF("TSL1401: Initialization complete\r\n");
    PRINTF("TSL1401: Pixels=%d, Clock=%d Hz, Integration=%d ms\r\n",
           TSL1401_PIXEL_COUNT, TSL1401_CLK_FREQUENCY,
           TSL1401_INTEGRATION_TIME_MS);
}

void TSL1401_StartAcquisition(void)
{
    g_acquisitionCounter = 0U;
}

bool TSL1401_IsDataReady(void)
{
    return (g_acquisitionCounter >= TSL1401_ACQUISITIONS);
}

uint32_t TSL1401_GetPixelData(uint32_t *pixelData, uint32_t size)
{
    uint32_t copySize = (size < TSL1401_PIXEL_COUNT) ? size : TSL1401_PIXEL_COUNT;
    memcpy(pixelData, (const void *)g_pixelBuffer, copySize * sizeof(uint32_t));
    return copySize;
}

void TSL1401_ResetCounter(void)
{
    g_acquisitionCounter = 0U;
}

uint32_t TSL1401_GetAcquisitionCount(void)
{
    return g_acquisitionCounter;
}
