/**
  ******************************************************************************
  * @file    backlight.c  (HAL 版)
  * @brief   补光 LED 开关：PB12 推挽输出，高电平点亮
  ******************************************************************************
  */
#include "main.h"
#include "backlight.h"

static uint8_t s_on = 0;

void Backlight_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    g.Pin   = GPIO_PIN_12;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);

    s_on = 0;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);   /* 上电默认熄灭 */
}

void Backlight_Set(uint8_t on)
{
    s_on = on ? 1U : 0U;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12,
                      s_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Backlight_Toggle(void)
{
    Backlight_Set(s_on ? 0U : 1U);
}

uint8_t Backlight_Get(void)
{
    return s_on;
}
