/**
  ******************************************************************************
  * @file    qr_scan.c  (HAL 版)
  * @brief   第二路摄像头 USART3：二维码任务码接收（全双工）
  *
  * 同一路串口复用为调试命令通道：帧体以 "flag," 开头的交给二维码，
  * 其余交给 Cmd_Exec()（mcu_cmd.c）。
  ******************************************************************************
  */
#include "main.h"
#include "qr_scan.h"
#include "frame.h"
#include "mcu_cmd.h"
#include <string.h>

UART_HandleTypeDef huart3;

static FrameRx_t s_qr;
static uint8_t   s_rx_byte;

uint8_t QR_GetRxBuf(void) { return s_rx_byte; }
char             g_qr_code[QR_CODE_MAX];
volatile uint8_t g_qr_ready = 0;
static volatile uint8_t s_ready;

void QR_Init(uint32_t baud)
{
    GPIO_InitTypeDef g = {0};

    Frame_Init(&s_qr);

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /* PB10 = USART3_TX 复用推挽，PB11 = USART3_RX 浮空输入 */
    g.Pin   = GPIO_PIN_10;
    g.Mode  = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    g.Pin  = GPIO_PIN_11;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &g);

    huart3.Instance          = USART3;
    huart3.Init.BaudRate     = baud;
    huart3.Init.WordLength   = UART_WORDLENGTH_8B;
    huart3.Init.StopBits     = UART_STOPBITS_1;
    huart3.Init.Parity       = UART_PARITY_NONE;
    huart3.Init.Mode         = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart3);

    HAL_NVIC_SetPriority(USART3_IRQn, 4, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1);
}

void QR_FeedByte(uint8_t c)
{
    Frame_FeedByte(&s_qr, c);
}

void QR_Rearm(void)
{
    HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1);
}

void QR_Poll(void)
{
    char body[FR_BODY_SZ];

    while (Frame_Poll(&s_qr, body, FR_BODY_SZ))
    {
        if (!(body[0] == 'f' && body[1] == 'l' && body[2] == 'a' &&
              body[3] == 'g' && body[4] == ','))
        {
            Cmd_Exec(body);                 /* 非二维码帧 -> 调试命令 */
            continue;
        }
        QR_HandleCode(body + 5);
    }
}

/* 收到二维码任务码，拷贝并置就绪 */
void QR_HandleCode(const char *body)
{
    uint8_t i;
    for (i = 0; i + 1U < QR_CODE_MAX && body[i]; i++)
        g_qr_code[i] = body[i];
    g_qr_code[i] = 0;
    g_qr_ready = 1;
}

void QR_SendByte(uint8_t b)
{
    HAL_UART_Transmit(&huart3, &b, 1, 10);
}

void QR_SendStr(const char *s)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)s, (uint16_t)strlen(s), 20);
}
