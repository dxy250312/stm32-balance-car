#include "car.h"
#include "config.h"
#include "mpu6050.h"
#include "display.h"
#include "tim.h"
#include "usart.h"

static Balance controller;
static volatile uint8_t active, command;
static uint8_t rx;
static volatile uint32_t last_frame, last_echo;
static volatile int distance_cm, encoder_l, encoder_r;
static uint16_t prev_l, prev_r;
static uint8_t have_sample;

/* Signed PWM. The positive direction matches the original 520 wiring. */
static void motors(int l, int r)
{
    l *= LEFT_POLARITY;
    r *= RIGHT_POLARITY;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, l > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, l < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, r > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, r < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    TIM1->CCR4 = (uint32_t)(l < 0 ? -l : l);
    TIM1->CCR1 = (uint32_t)(r < 0 ? -r : r);
}

static void shutdown_drive(void)
{
    active = 0;
    Balance_Stop(&controller);
    motors(0, 0);
}

void Car_Start(void)
{
    HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);
    motors(0, 0);
    Display_Init();
    if (HAL_TIM_Base_Start(&htim3) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK ||
        HAL_UART_Receive_IT(&huart3, &rx, 1) != HAL_OK || !MPU_Init()) {
        shutdown_drive();
        return;
    }
    /* EXTI2 can preempt the software I2C transfer to time the echo. */
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 1, 0);
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5);
    last_frame = HAL_GetTick();
    active = 1;
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart3) {
        command = rx;
        HAL_UART_Receive_IT(uart, &rx, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart3) {
        command = 0;
        HAL_UART_Receive_IT(uart, &rx, 1);
    }
}

static int recent_distance(uint32_t now)
{
    return now - last_echo < 250U ? distance_cm : 0;
}

static void control_frame(void)
{
    ImuSample sample;
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - last_frame;
    uint16_t l = (uint16_t)TIM2->CNT, r = (uint16_t)TIM4->CNT;
    if (!MPU_Read(&sample)) {
        shutdown_drive();
        return;
    }
    encoder_l = (int16_t)(l - prev_l);
    encoder_r = -(int16_t)(r - prev_r);
    prev_l = l;
    prev_r = r;
    last_frame = now;
    if (!have_sample) {
        have_sample = 1;
        return;
    }
    Balance_Step(&controller, &sample, elapsed * 0.001f, encoder_l, encoder_r,
                 command, recent_distance(now));
    if (controller.mode == STOPPED) shutdown_drive();
    else motors(controller.pwm_l, controller.pwm_r);
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    static uint16_t rise;
    static uint8_t waiting;
    if (!active) return;
    if (pin == GPIO_PIN_5) {
        control_frame();
    } else if (pin == GPIO_PIN_2) {
        uint16_t now = (uint16_t)TIM3->CNT;
        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) {
            rise = now;
            waiting = 1;
        } else if (waiting) {
            uint16_t us = (uint16_t)(now - rise);
            waiting = 0;
            distance_cm = us <= 24000U ? us / 58 : 0;
            last_echo = HAL_GetTick();
        }
    }
}

/* SysTick still runs if the MPU interrupt wire is disconnected. */
void Car_CheckTimeout(void)
{
    uint32_t mask;
    if (!active) return;
    mask = __get_PRIMASK();
    __disable_irq();
    if (active && HAL_GetTick() - last_frame >= TIMEOUT_MS) shutdown_drive();
    __set_PRIMASK(mask);
}

void Car_Poll(void)
{
    static uint32_t previous;
    uint32_t now = HAL_GetTick();
    if (now - previous >= 100U) {
        uint32_t mask;
        Mode mode;
        int l, r;
        float angle, bias;
        previous = now;
        if (active) {
            uint16_t begin;
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
            begin = (uint16_t)TIM3->CNT;
            while ((uint16_t)(TIM3->CNT - begin) < 12U) { }
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
        }
        mask = __get_PRIMASK();
        __disable_irq();
        mode = controller.mode;
        angle = controller.roll.angle;
        bias = controller.roll.bias;
        l = encoder_l;
        r = encoder_r;
        __set_PRIMASK(mask);
        Display_Update(mode, angle, bias, l, r, recent_distance(now));
    }
}
