#ifndef INC_APP_RTOS_H_
#define INC_APP_RTOS_H_

#include <stdint.h>
#include "bmi088.h"

typedef struct
{
    uint32_t              seq;               
    BMI088_Data_t         accel[TOTAL_IMU];
    BMI088_Data_t         gyro[TOTAL_IMU];
    BMI088_Data_Fusion_t  fused;
} IMU_Sample_t;

#define IMU_TASK_PRIORITY   4U
#define SD_TASK_PRIORITY    2U

#define SAMPLE_TICK_Q_LEN   4U
#define SPI_EVENT_Q_LEN     1U
#define IMU_SAMPLE_Q_LEN    64U  
#define SD_SYNC_PERIOD_MS   1000U
#define SD_EVENT_Q_LEN      1U

#define SD_EVT_WRITE_DONE   1U
#define SD_EVT_WRITE_ERROR  2U

extern volatile uint32_t stat_tick_dropped;  
extern volatile uint32_t stat_spi_errors;    
extern volatile uint32_t stat_sample_dropped;
extern volatile uint32_t stat_sd_errors;     

void App_RTOS_Init(void);

void App_RTOS_SampleTickFromISR(void);                       
void App_RTOS_SpiEventFromISR(BMI088_DMA_State_t state);     
void App_RTOS_SdEventFromISR(uint8_t event);                 

uint32_t App_RTOS_SdWaitEventFlush(uint32_t timeout_ms);
void    App_RTOS_SdEventFlush(void);

#endif /* INC_APP_RTOS_H_ */
