/**
  ******************************************************************************
  * @file    vision.c  (HAL 版)
  * @brief   USART1 摄像头帧接收（<<X,dx,Y,dy>>），全程非阻塞
  *
  * 成帧复用 frame.c 的 s_cam 实例；中断只负责把字节喂进环形缓冲，
  * 主循环调 Vision_Poll() 取帧。半包/粘包/超长帧都能自动恢复。
  ******************************************************************************
  */
#include "main.h"
#include "vision.h"
#include "track.h"
#include "track_config.h"
#include "frame.h"
#include <string.h>

#define BODY_SZ  FR_BODY_SZ

UART_HandleTypeDef huart1;

static FrameRx_t s_cam;
static uint8_t   s_rx_byte;

extern volatile uint32_t g_ms;
extern volatile uint32_t g_last_frame_ms;

void Vision_Init(uint32_t baud)
{
    GPIO_InitTypeDef g = {0};

    Frame_Init(&s_cam);

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    /* PA9 = USART1_TX 复用推挽，PA10 = USART1_RX 浮空输入 */
    g.Pin   = GPIO_PIN_9;
    g.Mode  = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    g.Pin  = GPIO_PIN_10;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);

    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = baud;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart1);

    HAL_NVIC_SetPriority(USART1_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    /* 启动单字节中断接收，回调里重装 */
    HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1);
}

/* USART1 接收完成回调（HAL 弱函数，按外设区分） */
#include "qr_scan.h"

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        Frame_FeedByte(&s_cam, s_rx_byte);
        HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1);   /* 重装 */
    }
    else if (huart->Instance == USART3)
    {
        QR_FeedByte(huart->pRxBuffPtr ? *huart->pRxBuffPtr : 0);
        QR_Rearm();
    }
}

/* 错误回调：ORE 等错误不处理会导致彻底停摆 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    __HAL_UART_CLEAR_OREFLAG(huart);
    if (huart->Instance == USART1)
    {
        HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1);
    }
    else if (huart->Instance == USART3)
    {
        QR_Rearm();
    }
}

/* 取一帧有效的 <<X,dx,Y,dy>>；没凑齐返回 0 */
uint8_t Vision_Poll(VisionFrame_t *f)
{
    char body[BODY_SZ];

    while (Frame_Poll(&s_cam, body, BODY_SZ)) {
        const char *p = body;
        int32_t vx, vy;

        if (p[0] != 'X' || p[1] != ',') continue;
        p += 2;
        if (!parse_i(&p, &vx)) continue;
        if (*p++ != ',' || *p++ != 'Y' || *p++ != ',') continue;
        if (!parse_i(&p, &vy) || *p != 0) continue;

        f->dx = (int16_t)vx;
        f->dy = (int16_t)vy;
        f->valid = (vx != LOST_SENTINEL && vy != LOST_SENTINEL);
        f->stamp_ms = g_ms;
        g_last_frame_ms = g_ms;
        return 1;
    }
    return 0;
}

/* 向摄像头发短命令（<=16 字节），阻塞约 1.4ms 可接受 */
void Vision_SendStr(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 10);
}

uint32_t Vision_AgeMs(void)
{
    uint32_t age;
    __disable_irq();
    age = g_ms - g_last_frame_ms;
    __enable_irq();
    return age;
}
