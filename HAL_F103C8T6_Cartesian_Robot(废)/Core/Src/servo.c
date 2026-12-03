/**
  ******************************************************************************
  * @file    servo.c  (HAL 版)
  * @brief   MG995 舵机驱动：TIM4_CH1 -> PB6，50Hz PWM
  *
  * 时基：TIM4 挂 APB1，APB1 2 分频时定时器时钟 = 72MHz
  *       PSC = 72-1  -> 1MHz（1 count = 1us）
  *       ARR = 20000-1 -> 20ms = 50Hz
  *       比较值 = 高电平 us（600~2400）
  *
  * 帧同步推进放在主循环 10ms 任务里（2 分频 -> 20ms），不新增中断。
  ******************************************************************************
  */
#include "main.h"
#include "servo.h"

TIM_HandleTypeDef htim4;

typedef struct
{
    volatile uint16_t cur_us;       /* 当前实际输出脉宽，0 表示没输出 */
    volatile uint16_t tgt_us;       /* 目标脉宽 */
    volatile uint16_t step_us;      /* 每帧最多变化多少 us */
    uint16_t min_us;                /* 0 度对应脉宽 */
    uint16_t max_us;                /* 180 度对应脉宽 */
    uint8_t  tick_div;              /* 10ms -> 20ms 分频计数 */
} Servo_t;

static Servo_t s_servo =
{
    0,
    0,
    SERVO_SLEW_US,
    SERVO_MIN_US,
    SERVO_MAX_US,
    0
};

/* ---------------- 内部工具 ---------------- */
static float Servo_ClampAngle(float Angle)
{
    if (Angle < SERVO_ANGLE_MIN) return SERVO_ANGLE_MIN;
    if (Angle > SERVO_ANGLE_MAX) return SERVO_ANGLE_MAX;
    return Angle;
}

static uint16_t Servo_AngleToPulse(float Angle)
{
    uint16_t Span = (uint16_t)(s_servo.max_us - s_servo.min_us);
    return (uint16_t)(s_servo.min_us + (float)Span * Angle / SERVO_ANGLE_MAX + 0.5f);
}

static float Servo_PulseToAngle(uint16_t Pulse)
{
    uint16_t Span = (uint16_t)(s_servo.max_us - s_servo.min_us);
    if (Pulse <= s_servo.min_us || Span == 0) return SERVO_ANGLE_MIN;
    return (float)(Pulse - s_servo.min_us) * SERVO_ANGLE_MAX / (float)Span;
}

/* ---------------- 初始化 ---------------- */
void Servo_Init(void)
{
    GPIO_InitTypeDef        g  = {0};
    TIM_OC_InitTypeDef      oc = {0};
    TIM_ClockConfigTypeDef  ck = {0};
    TIM_MasterConfigTypeDef mc = {0};

    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* PB6 = TIM4_CH1，复用推挽输出 */
    g.Pin       = GPIO_PIN_6;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    htim4.Instance               = TIM4;
    htim4.Init.Prescaler         = 72 - 1;      /* 72MHz -> 1MHz */
    htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim4.Init.Period            = 20000 - 1;   /* 20ms */
    htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.RepetitionCounter = 0;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim4);

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim4, &oc, TIM_CHANNEL_1);

    s_servo.cur_us   = 0;
    s_servo.tgt_us   = 0;
    s_servo.step_us  = SERVO_SLEW_US;
    s_servo.min_us   = SERVO_MIN_US;
    s_servo.max_us   = SERVO_MAX_US;
    s_servo.tick_div = 0;

    (void)ck;
    (void)mc;
}

/* ---------------- 使能 / 释放 ---------------- */
void Servo_Enable(void)
{
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
}

void Servo_Disable(void)
{
    HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
    s_servo.cur_us = 0;
    s_servo.tgt_us = 0;
}

/* ---------------- 帧同步推进（10ms 调用） ---------------- */
void Servo_Tick(void)
{
    uint16_t Cur, Tgt, Step;

    if (++s_servo.tick_div < 2) return;     /* 10ms x 2 = 20ms */
    s_servo.tick_div = 0;

    if (s_servo.cur_us == 0) return;        /* 还没有输出，不动 */

    Cur  = s_servo.cur_us;
    Tgt  = s_servo.tgt_us;
    Step = s_servo.step_us;

    if (Cur < Tgt)
    {
        Cur = ((uint16_t)(Tgt - Cur) > Step) ? (uint16_t)(Cur + Step) : Tgt;
    }
    else if (Cur > Tgt)
    {
        Cur = ((uint16_t)(Cur - Tgt) > Step) ? (uint16_t)(Cur - Step) : Tgt;
    }

    if (Cur != s_servo.cur_us)
    {
        s_servo.cur_us = Cur;
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, Cur);
    }
}

/* ---------------- 运动控制 ---------------- */
void Servo_SetAngle(float Angle)
{
    Servo_SetPulse(Servo_AngleToPulse(Servo_ClampAngle(Angle)));
}

void Servo_SlewTo(float Angle)
{
    if (s_servo.cur_us == 0)            /* 还没输出过，直接给目标 */
    {
        Servo_SetAngle(Angle);
        return;
    }

    Servo_Enable();
    s_servo.tgt_us = Servo_AngleToPulse(Servo_ClampAngle(Angle));
}

uint8_t Servo_IsBusy(void)
{
    return (s_servo.cur_us != s_servo.tgt_us);
}

/* ---------------- 参数 / 状态 ---------------- */
void Servo_SetSlewUs(uint16_t UsPerFrame)
{
    if (UsPerFrame == 0) UsPerFrame = 1;
    s_servo.step_us = UsPerFrame;
}

void Servo_SetPulseRange(uint16_t MinUs, uint16_t MaxUs)
{
    if (MinUs >= MaxUs) return;
    s_servo.min_us = MinUs;
    s_servo.max_us = MaxUs;
}

void Servo_SetPulse(uint16_t PulseUs)
{
    if (PulseUs < s_servo.min_us) PulseUs = s_servo.min_us;
    if (PulseUs > s_servo.max_us) PulseUs = s_servo.max_us;

    if (PulseUs == s_servo.cur_us && PulseUs == s_servo.tgt_us) return;

    Servo_Enable();
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, PulseUs);
    s_servo.cur_us = PulseUs;
    s_servo.tgt_us = PulseUs;
}

uint16_t Servo_GetPulse(void)
{
    return s_servo.cur_us;
}

float Servo_GetAngle(void)
{
    return Servo_PulseToAngle(s_servo.cur_us);
}
