#include "./handle/bsp_handle.h"
 #include "main.h"
#include <string.h>

// 手柄按键状态变量（外部可访问）
HandleState handle_state = HANDLE_STATE_RELEASED;
static HandleState last_state = HANDLE_STATE_RELEASED; // 全程记录最后有效状态
static uint8_t input_states[5] = {0,0,0,0,0}; // 存储5个输入的状态
static uint8_t input_cnt[5] = {0};            // 去抖计数

// 初始化手柄GPIO
void Handle_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct;
    
    // 使能GPIO时钟
    HANDLE_INPUT1_CLK_ENABLE();
    HANDLE_INPUT2_CLK_ENABLE();
    HANDLE_INPUT3_CLK_ENABLE();
    HANDLE_INPUT4_CLK_ENABLE();
    HANDLE_INPUT5_CLK_ENABLE();
	  HANDLE_INPUT6_CLK_ENABLE();
    
    // 配置为下拉输入（未按下时低电平，按下接3V3为高电平）
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    
    GPIO_InitStruct.Pin = HANDLE_INPUT1_PIN;
    HAL_GPIO_Init(HANDLE_INPUT1_GPIO_PORT, &GPIO_InitStruct);
    
    GPIO_InitStruct.Pin = HANDLE_INPUT2_PIN;
    HAL_GPIO_Init(HANDLE_INPUT2_GPIO_PORT, &GPIO_InitStruct);
    
    GPIO_InitStruct.Pin = HANDLE_INPUT3_PIN;
    HAL_GPIO_Init(HANDLE_INPUT3_GPIO_PORT, &GPIO_InitStruct);
    
    GPIO_InitStruct.Pin = HANDLE_INPUT4_PIN;
    HAL_GPIO_Init(HANDLE_INPUT4_GPIO_PORT, &GPIO_InitStruct);
    
    GPIO_InitStruct.Pin = HANDLE_INPUT5_PIN;
    HAL_GPIO_Init(HANDLE_INPUT5_GPIO_PORT, &GPIO_InitStruct);
		
		GPIO_InitStruct.Pin = HANDLE_INPUT6_PIN;
    HAL_GPIO_Init(HANDLE_INPUT6_GPIO_PORT, &GPIO_InitStruct);
		
    handle_state = HANDLE_STATE_RELEASED;
		last_state = HANDLE_STATE_RELEASED;
    memset(input_cnt, 0, sizeof(input_cnt));
    memset(input_states, 0, sizeof(input_states));
}

// 扫描手柄按键状态（带防抖）
void Handle_Scan(void) {
	  uint8_t currents[5]; // 实时读取5个引脚状态
    HandleState new_state = HANDLE_STATE_RELEASED;
    uint8_t pressed_key = 0xFF; // 记录当前有效按键（仅一个）
	
	  // 读取使能引脚状态（1=连通，0=未连通）
    uint8_t enable_state = HAL_GPIO_ReadPin(HANDLE_INPUT6_GPIO_PORT, HANDLE_INPUT6_PIN);
    if (enable_state == 0) {
        // 使能引脚未连通：忽略其他按键，强制设为释放状态
        if (handle_state != HANDLE_STATE_RELEASED) {
            handle_state = HANDLE_STATE_RELEASED;
            last_state = HANDLE_STATE_RELEASED;
        }
        return; // 直接退出，不处理其他按键
    }
    
    // 1. 读取所有引脚实时状态（0=未按，1=按下）
    currents[0] = HAL_GPIO_ReadPin(HANDLE_INPUT1_GPIO_PORT, HANDLE_INPUT1_PIN); // 爬升
    currents[1] = HAL_GPIO_ReadPin(HANDLE_INPUT2_GPIO_PORT, HANDLE_INPUT2_PIN); // 盘旋
    currents[2] = HAL_GPIO_ReadPin(HANDLE_INPUT3_GPIO_PORT, HANDLE_INPUT3_PIN); // 快速收线
    currents[3] = HAL_GPIO_ReadPin(HANDLE_INPUT4_GPIO_PORT, HANDLE_INPUT4_PIN); // 慢速收线
    currents[4] = HAL_GPIO_ReadPin(HANDLE_INPUT5_GPIO_PORT, HANDLE_INPUT5_PIN); // 停止
    
    // 2. 按键防抖处理（连续5次状态一致才确认）
    for (uint8_t i = 0; i < 5; i++) {
        if (currents[i] == input_states[i]) {
            input_cnt[i] = 0; // 状态不变，重置计数
        } else {
            if (++input_cnt[i] >= 5) { // 累计5次变化一致则确认
                input_states[i] = currents[i];
                input_cnt[i] = 0;
            }
        }
    }

    // 3. 处理多按键冲突（仅识别最后一个按下的按键）
    for (uint8_t i = 0; i < 5; i++) {
        if (input_states[i] == 1) { // 按键按下
            pressed_key = i; // 覆盖前一个按键，确保最后按下的生效
        }
    }
    
    // 4. 映射按键到状态
    if (pressed_key != 0xFF) {
        switch (pressed_key) {
            case 0: new_state = HANDLE_STATE_CLIMB; break;
            case 1: new_state = HANDLE_STATE_HOVER; break;
            case 2: new_state = HANDLE_STATE_FAST; break;
            case 3: new_state = HANDLE_STATE_SLOW; break;
            case 4: new_state = HANDLE_STATE_STOP; break;
            default: new_state = HANDLE_STATE_RELEASED; break;
        }
    }

    // 5. 状态变化时才更新（避免重复触发）
    if (new_state != last_state) {
        handle_state = new_state;
        last_state = new_state;
    }
}

// 获取手柄状态（供外部调用）
HandleState Handle_GetState(void) {
    return handle_state;
}
