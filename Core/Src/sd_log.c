/*
 * sd_log.c
 *
 *  Created on: 21-Nov-2026
 *      Author: sriramkumark
 */
#include "main.h"

#include "sd_log.h"
#include "fatfs.h"
#include "csv_log.h"
#include <stdio.h>
#include "string.h"
#include "sd_diskio.h"
#include "bsp_driver_sd.h"
#include "FreeRTOS.h"
#include "task.h"
#include "rtos.h"
extern SD_HandleTypeDef hsd1;
#define SD_DMA_BUFFER_SIZE 4096U

__attribute__((section(".RAM_D1"), aligned(32)))
static uint8_t sd_dma_buffer[SD_DMA_BUFFER_SIZE];

static uint8_t sd_file_open = 0U;
FRESULT SD_Logger_Init(void)
{
    FRESULT result;
    char file_path[32];
    char header[LOG_BUFFER];
    int header_length;
    UINT bytes_written;

    if (retSD != 0U)
    {
        return FR_NOT_READY;
    }

    result = f_mount(&SDFatFS, (TCHAR const *)SDPath, 1);

    if (result != FR_OK)
    {
        return result;
    }

    snprintf(file_path, sizeof(file_path),
             "%s/BMI088_Log.CSV", SDPath);

    result = f_open(&SDFile, file_path, FA_OPEN_ALWAYS | FA_WRITE);

    if (result != FR_OK)
    {
        return result;
    }

    sd_file_open = 1U;

    if (f_size(&SDFile) == 0U)
    {
        header_length = csv_log_Header(
            header, sizeof(header));

        if (header_length <= 0)
        {
            SD_Logger_Close();
            return FR_INVALID_PARAMETER;
        }

        result = f_write(&SDFile, header,
                         (UINT)header_length, &bytes_written);

        if (result != FR_OK ||
            bytes_written != (UINT)header_length)
        {
            SD_Logger_Close();
            return (result != FR_OK) ? result : FR_DISK_ERR;
        }
    }

    result = f_lseek(&SDFile, f_size(&SDFile));

    if (result != FR_OK)
    {
        SD_Logger_Close();
        return result;
    }

    return FR_OK;
}

FRESULT SD_Logger_Append(const char *buffer, uint16_t length)
{
    FRESULT result;
    UINT bytes_written;

    if ((buffer == NULL) || (sd_file_open == 0U))
    {
        return FR_INVALID_OBJECT;
    }

    result = f_write(&SDFile, buffer, (UINT)length, &bytes_written);

    if (result != FR_OK)
    {
        return result;
    }

    return (bytes_written == (UINT)length) ? FR_OK : FR_DISK_ERR;
}

FRESULT SD_Logger_Sync(void)
{
    if (sd_file_open == 0U)
    {
        return FR_INVALID_OBJECT;
    }

    return f_sync(&SDFile);
}

FRESULT SD_Logger_Close(void)
{
    FRESULT result;

    if (sd_file_open == 0U)
    {
        return FR_OK;
    }

    result = f_close(&SDFile);

    if (result == FR_OK)
    {
        sd_file_open = 0U;
    }

    return result;
}

// void BSP_SD_WriteCpltCallback(void)
// {
//     App_RTOS_SdEventFromISR(SD_EVT_WRITE_DONE);
// }

void HAL_SD_ErrorCallback(SD_HandleTypeDef *hsd)
{
    if (hsd == &hsd1)
    {
        App_RTOS_SdEventFromISR(SD_EVT_WRITE_ERROR);
    }
}

uint8_t BSP_SD_WriteBlocks(uint32_t *pData,
                           uint32_t WriteAddr,
                           uint32_t NumOfBlocks,
                           uint32_t Timeout)
{
    uint32_t blocks_to_write;
    uint32_t remaining = NumOfBlocks;
    uint32_t sector = WriteAddr;
    TickType_t start;

    if (pData == NULL || NumOfBlocks == 0U)
    {
        return MSD_ERROR;
    }

    while (remaining > 0U)
    {
        blocks_to_write = (remaining > 8U) ? 8U : remaining;

        memcpy(sd_dma_buffer,
               (uint8_t *)pData,
               blocks_to_write * 512U);

        App_RTOS_SdEventFlush();
        start = xTaskGetTickCount();

        if (HAL_SD_WriteBlocks_DMA(&hsd1,
                                   sd_dma_buffer,
                                   sector,
                                   blocks_to_write) != HAL_OK)
        {
            return MSD_ERROR;
        }

        if (App_RTOS_SdWaitEventFlush(Timeout) != SD_EVT_WRITE_DONE)
        {
            (void)HAL_SD_Abort(&hsd1);
            return MSD_ERROR;
        }

        while (HAL_SD_GetCardState(&hsd1) != HAL_SD_CARD_TRANSFER)
        {
            if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(Timeout))
            {
                return MSD_ERROR;
            }
            vTaskDelay(1);
        }

        pData += blocks_to_write * 128U;
        sector += blocks_to_write;
        remaining -= blocks_to_write;
    }

    return MSD_OK;
}
