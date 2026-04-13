//
// Created by Hanjiang
// 红外遥控接收 — MasterControl
// 功能：裁判通过遥控器确认某扇叶被击中后，按 OK(0x15) 键，
//       主控板接收到 IR 信号后调用 IR_inject_hit()，
//       将命中事件注入 strike_queue，触发 activated_groups++。
//

#include "stm32f1xx_hal.h"
#include "infrared.h"
#include "Timer.h"
#include "light.h"
#include <stdio.h>

/* ===== NEC 红外协议解码 ===== */
static uint16_t IR_Time;       // 相邻两次下降沿的时间间隔（us）
static uint8_t  IR_State = 0;  // 状态机：0=等待引导码  1=引导码已收  2=收数据
static uint8_t  IR_Data[4];    // 4 字节原始数据
static uint8_t  IR_pData = 0;  // 当前已接收比特数（0-31）
static uint8_t  IR_Address;    // 地址码
static uint8_t  IR_Command;    // 命令码

/* 正向声明 */
static void IR_process_command(uint8_t addr, uint8_t cmd);

/* ============================================================
 * HAL_GPIO_EXTI_Callback
 * 利用 GPIOA PIN_3（IR 接收头输出脚）的下降沿中断，
 * 配合 TIM4 自由计数器测量脉冲间隔，完成 NEC 解码。
 * TIM4 同时用于 Timer.c 的 10ms tick，两者通过
 * TIM4_StartCounter / TIM4_GetCounter 共享（原始设计）。
 * ============================================================ */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != GPIO_PIN_3)
        return;

    /* NEC 协议：低电平有效，检测下降沿 */
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) != GPIO_PIN_RESET)
        return;

    if (IR_State == 0)
    {
        /* 等待引导码起始 */
        TIM4_StartCounter();
        IR_State = 1;
    }
    else if (IR_State == 1)
    {
        IR_Time = TIM4_GetCounter();
        TIM4_StartCounter();

        if (IR_Time > 13000U && IR_Time < 14000U)
        {
            /* 引导码 ~13500us — 数据帧开始 */
            IR_State = 2;
        }
        else if (IR_Time > 10750U && IR_Time < 11750U)
        {
            /* 重复码 ~11250us — 忽略重复 */
            IR_State = 0;
        }
        else
        {
            /* 无效间隔，重新寻找引导码 */
            IR_State = 1;
        }
    }
    else if (IR_State == 2)
    {
        IR_Time = TIM4_GetCounter();
        TIM4_StartCounter();

        if (IR_Time > 620U && IR_Time < 1420U)
        {
            /* 逻辑 0：~1120us */
            IR_Data[IR_pData / 8] &= ~(0x01u << (IR_pData % 8));
            IR_pData++;
        }
        else if (IR_Time > 1750U && IR_Time < 2750U)
        {
            /* 逻辑 1：~2250us */
            IR_Data[IR_pData / 8] |= (0x01u << (IR_pData % 8));
            IR_pData++;
        }
        else
        {
            /* 时序错误，重置 */
            IR_pData = 0;
            IR_State = 1;
            return;
        }

        if (IR_pData >= 32U)
        {
            IR_pData   = 0;
            IR_Address = IR_Data[0];
            IR_Command = IR_Data[2];
            IR_State   = 0;

            IR_process_command(IR_Address, IR_Command);
        }
    }
}

/* ============================================================
 * IR_process_command — 处理解码完成的遥控器指令
 *
 * 按键定义：
 *   0x45 电源键 → 切换大符/小符模式
 *   0x16 "0"键  → 切换红/蓝阵营颜色
 *   0x5A "6"键  → 重置当前模式（重新开始）
 * ============================================================ */
static void IR_process_command(uint8_t addr, uint8_t cmd)
{
    /* 仅处理地址码 0x00，防止噪声误触发 */
    if (addr != 0x00U)
        return;

    /* 电源键 → 切换大符/小符模式 */
    if (cmd == 0x45U)
    {
        LED_SwitchGameMode();
        return;
    }

    /* 0 键 → 切换阵营颜色 */
    if (cmd == 0x16U)
    {
        LED_SwitchColor();
        return;
    }

    /* 6 键 → 重置当前模式，重新开始（触发超时逻辑） */
    if (cmd == 0x5AU)
    {
        Timer_reset();  // 重置计时器，触发超时重新开始
        printf("Reset game\r\n");
        return;
    }
}

/* ============================================================
 * 保留接口供外部查询（可选）
 * ============================================================ */
uint8_t IR_GetAddress(void) { return IR_Address; }
uint8_t IR_GetCommand(void) { return IR_Command; }