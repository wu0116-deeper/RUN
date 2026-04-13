#ifndef MASTERCONTROL_LIGHT_H
#define MASTERCONTROL_LIGHT_H

#include "ws2812b_hal.h"

typedef enum { LEAF_OFF, LEAF_STRIKING, LEAF_STRUCK} LED_Leaf_Mode_t;

typedef enum { LEAF_1, LEAF_2, LEAF_3, LEAF_4, LEAF_5} Leaf_NUM_t;

typedef enum { RedState, BlueState, DebugState} LED_State_t;

typedef enum {
    MODE_DaFu   = 0,  // 大符模式：每次亮2个，按组计数
    MODE_XiaoFu = 1   // 小符模式：每次亮1个，依次循环
} GameMode_t;

static const RGB_t R_red = {100, 0, 0};
static const RGB_t R_blue = {0, 0, 100};

void LED_Init();
void LED_Padding2Update();
void LED_SwitchGameMode();  // 切换游戏模式（供红外遥控调用）
void LED_SwitchColor();      // 切换颜色（供红外遥控调用）

#endif //MASTERCONTROL_LIGHT_H
