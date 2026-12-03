/**
  ******************************************************************************
  * @file    main.c  (HAL 版，完整)
  * @brief   机械臂主控（F103C8T6）—— 从寄存器版完整移植
  *
  * 已移植：stepper / servo / pid / backlight / vision / qr_scan / mcu_link /
  *         frame / lcd / track / yaw_track / mcu_cmd / auto_pickup / auto_place
  *
  * 未包含：mission / arm_put_ground / auto_ring（寄存器版里没有这几个文件）
  ******************************************************************************
  */
#include "main.h"
#include "stepper.h"
#include "servo.h"
#include "backlight.h"
#include "pid.h"
#include "track.h"
#include "track_config.h"
#include "vision.h"
#include "qr_scan.h"
#include "mcu_link.h"
#include "link_config.h"
#include "yaw_track.h"
#include "lcd.h"
#include "auto_pickup.h"
#include "auto_place.h"

#define SERVO_ANGLE_OPEN    65.0f

void SystemClock_Config(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    Stepper_Init();
    Backlight_Init();
    Servo_Init();

    LCD_Init();
    LCD_Fill(LCD_BLACK);

    Vision_Init(TRACK_UART_BAUD);
    QR_Init(TRACK_UART_BAUD);
    Track_Timer_Init();
    Track_Init();
    Link_Init(LINK_UART_BAUD);
    YawTrack_Init();

    /* 上电安全：等 H723 上线（收到 K 帧）才使能 AB、才动 Yaw */
    {
        uint32_t wait = 0;
        /* 最多等 10s（1000 x 10ms）。等不到也继续，但不转 Yaw（见下） */
        while (!Link_HasRx() && wait < 1000U)
        {
            Link_PollRx();
            QR_Poll();
            HAL_Delay(10);
            if ((++wait % 50U) == 0U)
            {
                HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
            }
        }
    }

    Stepper_Enable(AXIS_A, 1);
    Stepper_Enable(AXIS_B, 1);
    HAL_Delay(300);

    Stepper_MoveTo(AXIS_B, 20000, 24000, 400);
    {
        uint16_t guard = 0;
        while (Stepper_IsBusy(AXIS_B) && guard < 400U)
        {
            HAL_Delay(10);
            guard++;
        }
    }
    Stepper_MoveTo(AXIS_A, 2500, 12000, 250);
    if (Link_HasRx()) YawTrack_SetManual(-2007, 1500);   /* 没上线不转 Yaw */

    Servo_SetAngle(SERVO_ANGLE_OPEN);

    while (1)
    {
        if (g_tick_10ms)
        {
            g_tick_10ms = 0;

            Link_PollRx();
            QR_Poll();
            Track_Update();
            YawTrack_Update(Track_GetDx(), Track_GetDy(), Track_GetValid());
            Link_TxTick();
            AutoPlace_Tick();
            AutoPickup_Tick();
            Servo_Tick();
        }
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState       = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}
