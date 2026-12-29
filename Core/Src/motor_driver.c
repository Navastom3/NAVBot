#include "motor_driver.h"
#include "tim.h"
#include <stdio.h>

typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
    GPIO_TypeDef *port;
    unsigned bit;
} MotorPin;

static const MotorPin pins[2][4] = {
    {{&htim3, TIM_CHANNEL_1, GPIOB, 4}, {&htim3, TIM_CHANNEL_2, GPIOC, 7},
     {&htim2, TIM_CHANNEL_2, GPIOB, 3}, {&htim2, TIM_CHANNEL_3, GPIOB, 10}},
    {{&htim2, TIM_CHANNEL_1, GPIOA, 0}, {&htim2, TIM_CHANNEL_4, GPIOB, 11},
     {&htim4, TIM_CHANNEL_2, GPIOB, 7}, {&htim4, TIM_CHANNEL_1, GPIOB, 6}}
};

static char PortLetter(const MotorPin *p)
{
    return p->port == GPIOA ? 'A' : p->port == GPIOB ? 'B' : 'C';
}

static void ConfigurePins(uint32_t mode)
{
    GPIO_InitTypeDef cfg = {.Mode = mode, .Pull = GPIO_PULLDOWN,
                            .Speed = GPIO_SPEED_FREQ_LOW};
    for (unsigned d = 0; d < 2; ++d)
        for (unsigned i = 0; i < 4; ++i)
        {
            const MotorPin *p = &pins[d][i];
            cfg.Pin = 1U << p->bit;
            HAL_GPIO_WritePin(p->port, cfg.Pin, GPIO_PIN_RESET);
            HAL_GPIO_Init(p->port, &cfg);
        }
}

void Motor_CheckLevels(uint8_t driver, uint8_t input)
{
    unsigned levels = 0;
    unsigned expected = driver ? 1U << ((driver - 1U) * 4U + input - 1U) : 0U;
    for (unsigned d = 0; d < 2; ++d)
        for (unsigned i = 0; i < 4; ++i)
        {
            const MotorPin *p = &pins[d][i];
            if (HAL_GPIO_ReadPin(p->port, 1U << p->bit) == GPIO_PIN_SET)
                levels |= 1U << (4U * d + i);
        }
    if (levels != expected)
    {
        ConfigurePins(GPIO_MODE_INPUT);
        printf("ABORT pins released IDR=%02X expected=%02X (MD2:MD1)\r\n", levels, expected);
        Error_Handler();
    }
    printf("GPIO IDR MD1=%X MD2=%X (IN1=bit0)\r\n", levels & 15U, levels >> 4);
}

void Motor_CheckInputs(void)
{
    ConfigurePins(GPIO_MODE_INPUT);
    HAL_Delay(50);
    Motor_CheckLevels(0, 0);
}

#if MOTOR_GPIO_TEST
#include "cmsis_os.h"
void Motor_StaticTest(void)
{
    const uint32_t second = osKernelGetTickFreq();
    osDelay(5U * second);
    Motor_CheckLevels(0, 0);
    ConfigurePins(GPIO_MODE_OUTPUT_PP);
    Motor_CheckLevels(0, 0);
    for (unsigned d = 0; d < 2; ++d)
    {
        for (unsigned i = 0; i < 4; ++i)
        {
            const MotorPin *pin = &pins[d][i];
            uint16_t mask = 1U << pin->bit;
            printf("MD%u IN%u P%c%u HIGH for 5 seconds\r\n",
                   d + 1U, i + 1U, PortLetter(pin), pin->bit);
            HAL_GPIO_WritePin(pin->port, mask, GPIO_PIN_SET);
            osDelay(1U);
            Motor_CheckLevels(d + 1U, i + 1U);
            osDelay(5U * second - 1U);
            HAL_GPIO_WritePin(pin->port, mask, GPIO_PIN_RESET);
            osDelay(1U);
            Motor_CheckLevels(0, 0);
            printf("Both drivers LOW for 5 seconds\r\n");
            osDelay(5U * second - 1U);
            Motor_CheckLevels(0, 0);
        }
    }
}
#endif

static uint32_t DutyToCompare(uint32_t arr, uint8_t duty)
{
    /* 100% duty needs CCR > ARR. */
    return duty >= 100U ? (arr + 1U) : (arr + 1U) * duty / 100U;
}
/* Only check pin levels on idle channels. */
void Motor_CheckPWM(uint8_t driver, uint8_t input, uint8_t duty)
{
    for (unsigned d = 0; d < 2; ++d)
        for (unsigned i = 0; i < 4; ++i)
        {
            const MotorPin *pin = &pins[d][i];
            uint8_t target = (driver == d + 1U && input == i + 1U) ? duty : 0U;
            uint32_t expected = DutyToCompare(__HAL_TIM_GET_AUTORELOAD(pin->timer), target);
            if (__HAL_TIM_GET_COMPARE(pin->timer, pin->channel) != expected ||
                (!target && HAL_GPIO_ReadPin(pin->port, 1U << pin->bit) != GPIO_PIN_RESET))
            {
                ConfigurePins(GPIO_MODE_INPUT);
                printf("ABORT PWM mismatch MD%u IN%u\r\n", d + 1U, i + 1U);
                Error_Handler();
            }
        }
}

static uint8_t requested[2][4];

static unsigned TimerNumber(const MotorPin *pin)
{
    return pin->timer->Instance == TIM2 ? 2U :
           pin->timer->Instance == TIM3 ? 3U : 4U;
}

static void WritePWM(const MotorPin *pin, uint8_t duty)
{
    TIM_HandleTypeDef *htim = pin->timer;
    uint32_t channel = pin->channel;
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(htim);

    uint32_t compare = DutyToCompare(arr, duty);
    __HAL_TIM_SET_COMPARE(htim, channel, compare);
}

void Motor_Init(void)
{
    for (unsigned d = 0; d < 2; ++d)
    {
        for (unsigned i = 0; i < 4; ++i)
        {
            const MotorPin *pin = &pins[d][i];
            TIM_TypeDef *tim = pin->timer->Instance;
            unsigned bit = pin->bit;
            unsigned mode = (pin->port->MODER >> (2U * bit)) & 3U;
            unsigned af = (pin->port->AFR[bit / 8U] >> (4U * (bit % 8U))) & 15U;
            HAL_StatusTypeDef status = HAL_TIM_PWM_Start(pin->timer, pin->channel);
            if (status != HAL_OK || mode != 2U || af != (tim == TIM2 ? 1U : 2U) ||
                (pin->port->OTYPER & (1U << bit)) ||
                tim->ARR != 8499U || tim->PSC != 0U ||
                __HAL_TIM_GET_COMPARE(pin->timer, pin->channel) != 0U ||
                !(tim->CR1 & TIM_CR1_CEN) ||
                !(tim->CCER & (TIM_CCER_CC1E << pin->channel)))
            {
                ConfigurePins(GPIO_MODE_INPUT);
                printf("MD%u IN%u P%c%u mode=%u AF%u TIM%u CH%u start=%u ARR=%lu CCR=%lu CR1=%04lX CCER=%04lX\r\n",
                d + 1U, i + 1U, PortLetter(pin), bit, mode, af, TimerNumber(pin),
                (unsigned)(pin->channel / 4U + 1U), (unsigned)status,
                (unsigned long)tim->ARR, (unsigned long)__HAL_TIM_GET_COMPARE(pin->timer, pin->channel),
                (unsigned long)tim->CR1, (unsigned long)tim->CCER);
                printf("PWM init failed\r\n");
                Error_Handler();
            }
        }
    }
    Motor_StopAll();
}

void Motor_SetInput(uint8_t driver, uint8_t input, uint8_t duty)
{
    if (driver < 1 || driver > 2 || input < 1 || input > 4)
        return;

    unsigned d = driver - 1U;
    unsigned i = input - 1U;
    /* Stop before reversing. */
    if (duty && requested[d][i ^ 1U])
        return;
    if (duty > 100)
        duty = 100;
    if (duty)
        WritePWM(&pins[d][i ^ 1U], 0);
    WritePWM(&pins[d][i], duty);
    requested[d][i] = duty;
}

void Motor_StopAll(void)
{
    for (unsigned d = 1; d <= 2; ++d)
        for (unsigned i = 1; i <= 4; ++i)
            Motor_SetInput(d, i, 0);
}

uint8_t Motor_GetPWM(uint8_t driver, uint8_t input)
{
    if (driver < 1 || driver > 2 || input < 1 || input > 4)
        return 0;
    return requested[driver - 1][input - 1];
}
