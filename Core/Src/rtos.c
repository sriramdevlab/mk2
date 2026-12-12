#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "rtos.h"
#include "bmi088.h"
#include "csv_log.h"
#include "sd_log.h"

extern TIM_HandleTypeDef htim6;

#define SPI_XFER_TIMEOUT_MS   5U

static QueueHandle_t q_sampleTick; 
static QueueHandle_t q_spiEvent;
static QueueHandle_t q_imuSample;
static QueueHandle_t q_sdEvent;
static uint32_t tick_count = 0U;
volatile uint32_t stat_tick_dropped = 0U;
volatile uint32_t stat_spi_errors = 0U;
volatile uint32_t stat_sample_dropped = 0U;
volatile uint32_t stat_sd_errors = 0U;     

void App_RTOS_SampleTickFromISR(void)
{
  BaseType_t woken = pdFALSE;

    if (q_sampleTick == NULL)
    {
        return;
    }

    if (xQueueSendFromISR(q_sampleTick, &tick_count, &woken) != pdPASS)
    {
        stat_tick_dropped++;
    }
    tick_count++;

    portYIELD_FROM_ISR(woken);
}

void App_RTOS_SpiEventFromISR(BMI088_DMA_State_t state)
{
    BaseType_t woken = pdFALSE;
    uint8_t evt = (uint8_t)state;

    if (q_spiEvent == NULL)
    {
        return;
    }

    (void)xQueueSendFromISR(q_spiEvent, &evt, &woken);
    portYIELD_FROM_ISR(woken);
}

void App_RTOS_SdEventFromISR(uint8_t event)
{
    BaseType_t woken = pdFALSE;

    if (q_sdEvent == NULL)
    {
        return;
    }

    (void)xQueueSendFromISR(q_sdEvent, &event, &woken);
    portYIELD_FROM_ISR(woken);
}

uint32_t App_RTOS_SdWaitEventFlush(uint32_t timeout_ms){
   uint8_t evt = 0U;

    if (xQueueReceive(q_sdEvent, &evt, pdMS_TO_TICKS(timeout_ms)) != pdPASS)
    {
        return 0U;
    }
    return evt;
}

void App_RTOS_SdEventFlush(void)
{
    (void)xQueueReset(q_sdEvent);
}

static HAL_StatusTypeDef Imu_ReadOne(uint8_t index, uint8_t is_gyro)
{
    uint8_t evt = 0U;
    HAL_StatusTypeDef status;

    (void)xQueueReset(q_spiEvent);

    status = is_gyro ? IMU_DMA_StartGyro(index) : IMU_DMA_StartAccel(index);
    if (status != HAL_OK)
    {
        return status;
    }

    if (xQueueReceive(q_spiEvent, &evt, pdMS_TO_TICKS(SPI_XFER_TIMEOUT_MS)) != pdPASS)
    {
        IMU_DMA_Abort();
        return HAL_TIMEOUT;
    }

    if (evt != (uint8_t)BMI088_DMA_COMPLETE)
    {
        return HAL_ERROR;
    }

    return IMU_DMA_StoreResult(index);
}

static HAL_StatusTypeDef Imu_ReadFrame(void)
{
    for (uint8_t i = 0U; i < TOTAL_IMU; i++)
    {
        if (Imu_ReadOne(i, 0U) != HAL_OK) { return HAL_ERROR; }
        if (Imu_ReadOne(i, 1U) != HAL_OK) { return HAL_ERROR; }
    }
    return HAL_OK;
}

static void ImuTask(void *arg)
{
    (void)arg;
    uint32_t seq;
    IMU_Sample_t sample;

    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
    {
        Error_Handler();
    }

    for (;;)
    {
        xQueueReceive(q_sampleTick, &seq, portMAX_DELAY);

        if (Imu_ReadFrame() != HAL_OK)
        {
            stat_spi_errors++;
            continue;
        }

        fusion(accel_data, gyro_data, &fused_data);

        sample.seq = seq;
        for (uint8_t i = 0U; i < TOTAL_IMU; i++)
        {
            sample.accel[i] = accel_data[i];
            sample.gyro[i]  = gyro_data[i];
        }
        sample.fused = fused_data;

        if (xQueueSend(q_imuSample, &sample, 0U) != pdPASS)
        {
            stat_sample_dropped++;
        }
    }
}

static void SdTask(void *arg)
{
    (void)arg;
    IMU_Sample_t sample;
    char line[LOG_BUFFER];
    uint8_t sd_ready = (SD_Logger_Init() == FR_OK) ? 1U : 0U;
    uint8_t dirty = 0U;
    TickType_t last_sync = xTaskGetTickCount();

    if (!sd_ready)
    {
        stat_sd_errors++;
    }

    for (;;)
    {
        BaseType_t got = xQueueReceive(q_imuSample, &sample,
                                       pdMS_TO_TICKS(SD_SYNC_PERIOD_MS));

        if (got == pdPASS)
        {
            if (!sd_ready)
            {
                sd_ready = (SD_Logger_Init() == FR_OK) ? 1U : 0U;
            }

            int len = csv_log(line, sizeof(line), sample.accel, sample.gyro, &sample.fused);

            if (sd_ready && (len > 0) && ((size_t)len < sizeof(line)))
            {
                if (SD_Logger_Append(line, (uint16_t)len) == FR_OK)
                {
                    dirty = 1U;
                }
                else
                {
                    stat_sd_errors++;
                }
            }
            else if (!sd_ready)
            {
                stat_sd_errors++;
            }
        }

        if (dirty && ((got != pdPASS) ||
            ((xTaskGetTickCount() - last_sync) >= pdMS_TO_TICKS(SD_SYNC_PERIOD_MS))))
        {
            if (SD_Logger_Sync() != FR_OK)
            {
                stat_sd_errors++;
            }
            dirty = 0U;
            last_sync = xTaskGetTickCount();
        }
    }
}
void App_RTOS_Init(void)
{
    q_sampleTick = xQueueCreate(SAMPLE_TICK_Q_LEN, sizeof(uint32_t));
    q_spiEvent   = xQueueCreate(SPI_EVENT_Q_LEN,   sizeof(uint8_t));
    q_imuSample  = xQueueCreate(IMU_SAMPLE_Q_LEN,  sizeof(IMU_Sample_t));
    q_sdEvent    = xQueueCreate(SD_EVENT_Q_LEN,    sizeof(uint8_t));

    configASSERT(q_sampleTick && q_spiEvent && q_imuSample && q_sdEvent);

    BaseType_t ok = pdPASS;
    ok &= xTaskCreate(ImuTask, "imu", 384U,  NULL, IMU_TASK_PRIORITY, NULL);
    ok &= xTaskCreate(SdTask,  "sd",  1536U, NULL, SD_TASK_PRIORITY,  NULL);
    configASSERT(ok == pdPASS);
}
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    Error_Handler();
}

void vApplicationMallocFailedHook(void)
{
    Error_Handler();
}


