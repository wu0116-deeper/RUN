#include "stm32f1xx_hal.h"
#include "light.h"
#include "rand_creator.h"
#include "deliver.h"
#include "Timer.h"
#include "usart.h"

// ========== 游戏模式动态切换（通过红外遥控） ==========
GameMode_t current_game_mode = MODE_XiaoFu;  // 当前游戏模式（可通过红外切换）
// ====================================================

uint8_t debug = 0;
uint8_t timeout = 0;//超时标志

uint8_t total_struck; //总击打次数
uint8_t current_leaf;//当前扇叶

LED_State_t current_color = BlueState;//当前颜色
uint8_t leaf_ring_value[5] = {0, 0, 0, 0, 0}; //环数数组

LED_Leaf_Mode_t leafmode[5] = {LEAF_OFF, LEAF_OFF, LEAF_OFF, LEAF_OFF, LEAF_OFF};//当前状态

// 击打事件队列
typedef struct {
    uint8_t leaf_id;       // 扇叶ID (1-5)
    uint8_t ring;          // 环数
    uint8_t striking_flag; // 击打标志
} StrikeEvent_t;

#define STRIKE_QUEUE_SIZE 5
static volatile StrikeEvent_t strike_queue[STRIKE_QUEUE_SIZE];
static volatile uint8_t sq_head = 0;
static volatile uint8_t sq_tail = 0;

static uint8_t pending_new_round = 0; // 1 = 上一帧已发OFF，本帧选新扇叶
uint8_t post_hit_window = 0;          // 1 = 处于击中后1s等待窗口（Timer.c读此变量）

/*=== 令牌式反馈去重 ===*/
static uint8_t round_id = 0;

/* 主控端时间门限（ms）—— 安全兜底，防止 EXTI 未关好时的瞬态误报 */
#define MIN_MASTER_ACCEPT_MS  300U
static uint32_t striking_start_tick[5] = {0U};

/*=== 大符专用：激活进度跟踪 ===*/
uint8_t activated_groups = 0;            // 已成功激活的组数 (0-5)，达到5时完全激活
static uint8_t current_group_activated = 0;  // 当前组是否已计入进度

/*=== 小符专用：循环选择 ===*/
static uint8_t xiaofu_current_index = 0;  // 当前选中的扇叶索引(0-4)
static uint8_t xiaofu_struck_count = 0;   // 小符已击中次数

static RGB_t R_logo[64];   //存放R标志数据

uint8_t leaf1 = 0xFF;
uint8_t leaf2 = 0xFF;
static uint8_t              LEAF1_data[8];
static uint8_t              LEAF2_data[8];
static uint8_t              LEAF3_data[8];
static uint8_t              LEAF4_data[8];
static uint8_t              LEAF5_data[8];

void LED_Init()
{
    timeout = 1;  // 初始化时触发超时，让LED_Logic初始化
}


/*CAN中断回调函数（处理扇叶反馈）----------------------------------------------------------------------------*/
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);

    // PA7翻转表示收到CAN消息（已经正常工作）
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_7);

    // 去重：丢弃 round_id 不匹配的帧（旧轮延迟重发 / 跨轮乱序）
    if (rx_data[3] != round_id)
        return;

    // 一致性校验：StdId 应与帧内 leaf_id 字段对应（0x010 + leaf_id）
    if (rx_header.StdId != 0x010U + rx_data[0])
        return;

    // 写入队列（环形缓冲区），防止覆盖
    uint8_t next_tail = (sq_tail + 1) % STRIKE_QUEUE_SIZE;
    if (next_tail != sq_head)  // 队列未满才写入
    {
        strike_queue[sq_tail].leaf_id       = rx_data[0];
        strike_queue[sq_tail].striking_flag = rx_data[1];
        strike_queue[sq_tail].ring          = rx_data[2];
        sq_tail = next_tail;
    }

}
/*-------------------------------------------------------------------------------------*/

/*=== 小符模式逻辑 ===*/
void LED_Logic_XiaoFu(void)
{
    /*==========================================================
     *  小能量机关规则：
     *  1) 随机亮 1 个装甲模块 → LEAF_STRIKING
     *  2) 2.5s 内命中 → 该臂灯效完全点亮 (LEAF_STRUCK)，保持环数
     *  3) 进入下一轮，随机选择新的1个扇叶
     *  4) 2.5s 超时未击中 → **全部OFF，重新随机选**
     *==========================================================*/

    // ====== 2.5s 超时：未击中 → 全部OFF，重新随机选 ======
    if (timeout == 1)
    {
        timeout = 0;
        sq_head = sq_tail = 0;
        
        // 超时：清空所有状态
        for (uint8_t i = 0; i < 5; i++)
        {
            leafmode[i] = LEAF_OFF;
            leaf_ring_value[i] = 0;
        }
        xiaofu_struck_count = 0;  // 重置击中计数
        pending_new_round = 1;
        printf("XiaoFu timeout, reset all\r\n");
    }
    // ====== 新一轮：随机选1个扇叶 ======
    else if (pending_new_round == 1)
    {
        pending_new_round = 0;
        round_id++;

        // 全部完成检测（小符模式：击中5次即完成）
        if (xiaofu_struck_count >= 5)
        {
            static uint8_t  fully_activated = 0;
            static uint32_t fully_activated_tick = 0;
            #define XIAOFU_FULLY_ACTIVATED_HOLD_MS  3000U

            if (fully_activated == 0)
            {
                for (uint8_t i = 0; i < 5; i++)
                {
                    leafmode[i] = LEAF_STRUCK;
                    leaf_ring_value[i] = 10;
                }
                leaf1 = 0xFF;
                fully_activated = 1;
                fully_activated_tick = HAL_GetTick();
                printf("XiaoFu completed! All 5 hit.\r\n");
                return;
            }
            else if ((HAL_GetTick() - fully_activated_tick) >= XIAOFU_FULLY_ACTIVATED_HOLD_MS)
            {
                fully_activated = 0;
                xiaofu_struck_count = 0;
                for (uint8_t i = 0; i < 5; i++)
                {
                    leafmode[i] = LEAF_OFF;
                    leaf_ring_value[i] = 0;
                }
                leaf1 = 0xFF;
                sq_head = sq_tail = 0;
                pending_new_round = 1;
                return;
            }
            else
            {
                return;  // 保持全亮中
            }
        }

        // 随机选择一个扇叶（0-4）
        leaf1 = rand_create() % 5;
        leaf2 = 0xFF;  // 小符只用leaf1
        leafmode[leaf1] = LEAF_STRIKING;
        striking_start_tick[leaf1] = HAL_GetTick();
        sq_head = sq_tail = 0;
        Timer_reset();  // 开始 2.5s 倒计时
        printf("XiaoFu: Select leaf%d (%d/5 hit)\r\n", leaf1 + 1, xiaofu_struck_count);
    }
    // ====== 处理击打事件队列 ======
    else if (sq_head != sq_tail)
    {
        StrikeEvent_t ev = strike_queue[sq_head];
        sq_head = (sq_head + 1) % STRIKE_QUEUE_SIZE;

        /* 有效性校验 */
        if (ev.leaf_id < 1 || ev.leaf_id > 5 || ev.striking_flag != 1)
            return;

        uint8_t idx = ev.leaf_id - 1;  // 1-5 → 0-4

        /* 仅接受当前选中的扇叶 */
        if (idx != leaf1)
            return;

        /* 仅接受处于 STRIKING 状态的扇叶 */
        if (leafmode[idx] != LEAF_STRIKING)
            return;

        /* 主控端时间门限：过滤激活瞬间的噪声 */
        if ((HAL_GetTick() - striking_start_tick[idx]) < MIN_MASTER_ACCEPT_MS)
            return;

        /* ---- 确认有效命中 ---- */
        total_struck++;
        xiaofu_struck_count++;
        leafmode[idx] = LEAF_STRUCK;
        leaf_ring_value[idx] = ev.ring;
        
        printf("XiaoFu hit: leaf%d ring%d (%d/5)\r\n", idx + 1, ev.ring, xiaofu_struck_count);

        // 清空其他扇叶为OFF（已击中的保持STRUCK）
        for (uint8_t i = 0; i < 5; i++)
        {
            if (leafmode[i] == LEAF_STRIKING)  // 只清空STRIKING状态的
            {
                leafmode[i] = LEAF_OFF;
            }
        }
        
        pending_new_round = 1;  // 下一帧选新扇叶
    }
}

/*=== 大符模式逻辑 ===*/
void LED_Logic_DaFu(void)
{
    /*==========================================================
     *  大能量机关规则：
     *  1) 随机亮 2 个装甲模块 → LEAF_STRIKING
     *  2) 2.5s 内命中其中一个 → 该臂灯效完全点亮 (LEAF_STRUCK)，进度+1
     *  3) 进入下一轮，重新随机选2个
     *  4) 2.5s 超时未击中 → **进度清零，重新开始**
     *  5) 进度达到5 → 大符完成
     *==========================================================*/

    // ====== 2.5s 超时：未击中 → 进度清零，重新开始 ======
    if (timeout == 1)
    {
        timeout = 0;
        post_hit_window = 0;
        post_hit_timeout = 0;
        sq_head = sq_tail = 0;
        leaf1 = 0xFF;
        leaf2 = 0xFF;
        
        // 超时：进度清零，全部OFF
        activated_groups = 0;
        current_group_activated = 0;
        for (uint8_t i = 0; i < 5; i++)
        {
            leafmode[i] = LEAF_OFF;
            leaf_ring_value[i] = 0;
        }
        pending_new_round = 1;
        printf("DaFu timeout, progress reset to 0\r\n");
    }
    // ====== 新一轮：从全部 5 个中随机选 2 个 ======
    else if (pending_new_round == 1)
    {
        pending_new_round = 0;
        round_id++;

        /* 5组全部激活 → 大符完成 */
        if (activated_groups >= 5)
        {
            static uint8_t  fully_activated = 0;
            static uint32_t fully_activated_tick = 0;
            #define FULLY_ACTIVATED_HOLD_MS  3000U

            if (fully_activated == 0)
            {
                for (uint8_t i = 0; i < 5; i++)
                {
                    leafmode[i] = LEAF_STRUCK;
                    leaf_ring_value[i] = 10;
                }
                leaf1 = 0xFF;
                leaf2 = 0xFF;
                fully_activated = 1;
                fully_activated_tick = HAL_GetTick();
                printf("DaFu completed! 5/5 groups activated.\r\n");
                return;
            }
            else if ((HAL_GetTick() - fully_activated_tick) >= FULLY_ACTIVATED_HOLD_MS)
            {
                fully_activated = 0;
                activated_groups = 0;
                current_group_activated = 0;
                total_struck = 0;
                for (uint8_t i = 0; i < 5; i++)
                {
                    leafmode[i] = LEAF_OFF;
                    leaf_ring_value[i] = 0;
                }
                leaf1 = 0xFF;
                leaf2 = 0xFF;
                sq_head = sq_tail = 0;
                pending_new_round = 1;
                return;
            }
            else
            {
                return;  // 保持全亮中
            }
        }

        /* 随机选 2 个不同的叶片（0-4） */
        leaf1 = rand_create() % 5;
        uint8_t retry = 0;
        do {
            leaf2 = rand_create() % 5;
            retry++;
        } while (leaf2 == leaf1 && retry < 20);
        if (leaf2 == leaf1) leaf2 = (leaf1 + 1) % 5;

        leafmode[leaf1] = LEAF_STRIKING;
        leafmode[leaf2] = LEAF_STRIKING;
        striking_start_tick[leaf1] = HAL_GetTick();
        striking_start_tick[leaf2] = HAL_GetTick();
        sq_head = sq_tail = 0;
        Timer_reset();  // 开始 2.5s 倒计时
        printf("DaFu: Select leaf%d & leaf%d (progress=%d/5)\r\n", leaf1 + 1, leaf2 + 1, activated_groups);
    }
    // ====== 处理击打事件队列 ======
    else if (sq_head != sq_tail)
    {
        StrikeEvent_t ev = strike_queue[sq_head];
        sq_head = (sq_head + 1) % STRIKE_QUEUE_SIZE;

        /* 有效性校验 */
        if (ev.leaf_id < 1 || ev.leaf_id > 5 || ev.striking_flag != 1)
            return;

        uint8_t idx = ev.leaf_id - 1;  // 1-5 → 0-4

        /* 仅接受当前激活的扇叶 */
        if (idx != leaf1 && idx != leaf2)
            return;

        /* 仅接受处于 STRIKING 状态的扇叶 */
        if (leafmode[idx] != LEAF_STRIKING)
            return;

        /* 主控端时间门限：过滤激活瞬间的噪声 */
        if ((HAL_GetTick() - striking_start_tick[idx]) < MIN_MASTER_ACCEPT_MS)
            return;

        /* ---- 确认有效命中 ---- */
        total_struck++;
        leafmode[idx] = LEAF_STRUCK;
        leaf_ring_value[idx] = ev.ring;

        // 命中任一个扇叶 → 进度+1（每轮只计数一次）
        if (activated_groups < 5)
        {
            activated_groups++;
            printf("DaFu hit: leaf%d ring%d, progress=%d/5\r\n", idx + 1, ev.ring, activated_groups);
        }

        // 清空所有STRIKING状态（已击中的保持STRUCK）
        for (uint8_t i = 0; i < 5; i++)
        {
            if (leafmode[i] == LEAF_STRIKING)
            {
                leafmode[i] = LEAF_OFF;
            }
        }

        pending_new_round = 1;  // 下一帧重新选2个
    }
}

/*=== 主逻辑入口：根据模式调用对应逻辑 ===*/
void LED_Logic(void)
{
    if (current_game_mode == MODE_XiaoFu)
        LED_Logic_XiaoFu();
    else
        LED_Logic_DaFu();
}

void LED_Padding2Update()
{
    // 先执行逻辑处理（包括处理击打反馈）
    LED_Logic();
    
    // 然后准备数据并发送给所有扇叶
    // data[0] = current_color (0=RedState, 1=BlueState)
    // data[1] = leafmode (0=OFF, 1=STRIKING, 2=STRUCK)
    // data[2] = ring value (环数)
    // data[3] = activated_groups (进度)
    // data[4] = round_id (令牌)
    // data[5] = game_mode (0=DaFu, 1=XiaoFu) 【新增】
    LEAF1_data[0] = LEAF2_data[0] = LEAF3_data[0] = LEAF4_data[0] = LEAF5_data[0] = current_color;
    LEAF1_data[3] = LEAF2_data[3] = LEAF3_data[3] = LEAF4_data[3] = LEAF5_data[3] = activated_groups;
    LEAF1_data[4] = LEAF2_data[4] = LEAF3_data[4] = LEAF4_data[4] = LEAF5_data[4] = round_id;
    LEAF1_data[5] = LEAF2_data[5] = LEAF3_data[5] = LEAF4_data[5] = LEAF5_data[5] = current_game_mode;
    
    static RGB_t R_color = {255, 0, 0};
    if(current_color == BlueState)
    {
        R_color = R_blue;
    }
    else
    {
        R_color = R_red;
    }
        LEAF1_data[1] = leafmode[LEAF_1];
        LEAF1_data[2] = leaf_ring_value[LEAF_1];
        LEAF_1_deliver(LEAF1_data);

        LEAF2_data[1] = leafmode[LEAF_2];
        LEAF2_data[2] = leaf_ring_value[LEAF_2];
        LEAF_2_deliver(LEAF2_data);

        LEAF3_data[1] = leafmode[LEAF_3];
        LEAF3_data[2] = leaf_ring_value[LEAF_3];
        LEAF_3_deliver(LEAF3_data);

        LEAF4_data[1] = leafmode[LEAF_4];
        LEAF4_data[2] = leaf_ring_value[LEAF_4];
        LEAF_4_deliver(LEAF4_data);

        LEAF5_data[1] = leafmode[LEAF_5];
        LEAF5_data[2] = leaf_ring_value[LEAF_5];
        LEAF_5_deliver(LEAF5_data);

    while (!ws2812b_IsReady());
    //pack R logo data
    for (uint8_t i = 0; i < 64; i++)
    {
        R_logo[i] = R_color;
    }
    ws2812b_M1H1_SendRGB(R_logo, 64);
}

/*=== 红外控制接口：切换游戏模式 ===*/
void LED_SwitchGameMode()
{
    // 切换模式
    current_game_mode = (current_game_mode == MODE_DaFu) ? MODE_XiaoFu : MODE_DaFu;
    
    // 重置所有状态
    timeout = 0;
    post_hit_window = 0;
    post_hit_timeout = 0;
    activated_groups = 0;
    xiaofu_struck_count = 0;
    total_struck = 0;
    pending_new_round = 1;
    sq_head = sq_tail = 0;
    leaf1 = 0xFF;
    leaf2 = 0xFF;
    
    for (uint8_t i = 0; i < 5; i++)
    {
        leafmode[i] = LEAF_OFF;
        leaf_ring_value[i] = 0;
    }
    
    printf("Mode switched to %s\r\n", current_game_mode == MODE_DaFu ? "DaFu" : "XiaoFu");
}

/*=== 红外控制接口：切换颜色 ===*/
void LED_SwitchColor()
{
    current_color = (current_color == RedState) ? BlueState : RedState;
    printf("Color switched to %s\r\n", current_color == RedState ? "Red" : "Blue");
}

