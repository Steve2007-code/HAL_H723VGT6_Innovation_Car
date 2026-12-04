/* PC 侧桩函数: 只满足链接, 不做任何运动学 */
#include "main.h"
#include "Chassis.h"
#include "Attitude.h"

uint32_t Tick = 0;
uint32_t g_sim_tick = 0;

Chassis_t  g_chassis;
float      g_ch_acc_v    = 0.45f;
float      g_ch_acc_jerk = 4.0f;
Attitude_t g_att;
volatile uint8_t  g_imu_dead = 0;
volatile uint32_t g_imu_restart_cnt = 0;
float g_gyro_scale = 1.0f;

float Attitude_WrapPi(float a)
{
    while (a >  3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}
void Attitude_ZeroYaw(void) { g_att.yaw = 0.0f; }
void Attitude_ForceRecover(void) {}

void Chassis_SetBodyVel(float vx, float vy, float wz)
{
    g_chassis.vx = vx;  g_chassis.vy = vy;  g_chassis.wz = wz;
}
void Chassis_Hold(void)
{
    g_chassis.vx = 0.0f;  g_chassis.vy = 0.0f;  g_chassis.wz = 0.0f;
}
void Time_Init(void) {}
