#include "FreeRTOS.h"
#include "task.h"

#include "main.h"
#include "cmsis_os.h"
#include "fdcan.h"
#include "motor_driver.h"

#include <stdio.h>
#include <stdint.h>

osThreadId_t defaultTaskHandle;
osThreadId_t MD_ControlHandle;
osThreadId_t CAN_PollingHandle;

const osThreadAttr_t defaultTask_attributes =
{
    .name = "defaultTask",
    .priority = (osPriority_t) osPriorityNormal,
    .stack_size = 256 * 4
};

const osThreadAttr_t MD_Control_attributes =
{
    .name = "MD_Control",
    .priority = (osPriority_t) osPriorityAboveNormal,
    .stack_size = 512 * 4
};

const osThreadAttr_t CAN_Polling_attributes =
{
    .name = "CAN_Polling",
    .priority = (osPriority_t) osPriorityNormal,
    .stack_size = 512 * 4
};

void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);

void MX_FREERTOS_Init(void);

void MX_FREERTOS_Init(void)
{
    defaultTaskHandle =
        osThreadNew(StartDefaultTask,
                    NULL,
                    &defaultTask_attributes);

    MD_ControlHandle =
        osThreadNew(StartTask02,
                    NULL,
                    &MD_Control_attributes);

    CAN_PollingHandle =
        osThreadNew(StartTask03,
                    NULL,
                    &CAN_Polling_attributes);
}

void StartDefaultTask(void *argument)
{
    (void) argument;

    printf("Default task started\r\n");

    for (;;)
    {
        osDelay(1000);
    }
}

void StartTask02(void *argument)
{
    (void) argument;

#if MOTOR_GPIO_TEST
    Motor_StaticTest();
#else
    /* IN1 and IN3 select one direction per motor. */
    static const struct { uint8_t driver, input; } motors[] = {
        {1, 1}, {1, 3}, {2, 1}, {2, 3}
    };
    const uint8_t duty = 75;
    const uint32_t runTicks = 5U * osKernelGetTickFreq();
    printf("Motor demo | %u%% PWM | 5 seconds each\r\n", (unsigned)duty);
    printf("Starting in 5 seconds\r\n");
    osDelay(5U * osKernelGetTickFreq());

    for (unsigned i = 0; i < sizeof motors / sizeof motors[0]; ++i)
    {
        const uint8_t driver = motors[i].driver;
        const uint8_t input = motors[i].input;
        printf("Motor %u\r\n", i + 1U);
        Motor_SetInput(driver, input, duty);
        osDelay(1U); /* Wait for the timer update. */
        Motor_CheckPWM(driver, input, duty);
        osDelay(runTicks - 1U);
        Motor_SetInput(driver, input, 0);
        osDelay(1U);
        Motor_CheckPWM(0, 0, 0);
    }
#endif
    printf("Motor test complete, all stopped\r\n");
    osThreadExit();
}

void StartTask03(void *argument)
{
    (void) argument;

    FDCAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[64];

    printf("CAN task started\r\n");

    for (;;)
    {
        if (HAL_FDCAN_GetRxFifoFillLevel(
                &hfdcan1,
                FDCAN_RX_FIFO0) > 0)
        {
            if (HAL_FDCAN_GetRxMessage(
                    &hfdcan1,
                    FDCAN_RX_FIFO0,
                    &rxHeader,
                    rxData) == HAL_OK)
            {
                printf(
                    "CAN RX: ID=0x%03lX DLC=%lu DATA:",
                    (unsigned long) rxHeader.Identifier,
                    (unsigned long) rxHeader.DataLength
                );

                for (uint8_t i = 0; i < 8; i++)
                {
                    printf(" %02X", rxData[i]);
                }

                printf("\r\n");
            }
        }

        osDelay(10);
    }
}
