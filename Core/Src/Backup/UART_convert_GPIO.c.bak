#include "main.h"
extern UART_HandleTypeDef huart2;
/* UART_convert_GPIO.c */
/*
from UART to GPIO switch for battery level signaling during charging.
*/
void Switch_UART2_To_GPIO_Generic() {
    // 【進入充電模式】
    // 先殺掉 UART2，釋放 PB3 腳位控制權
    HAL_UART_DeInit(&huart2); 
    
    // 強制配置 PB3 為 GPIO 輸出模式
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    // 嘗試使用上拉(無效)
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    // 💡 增強點 2：啟動內部上拉電阻
    // 雖然是 Push-Pull，但多一個 Pull-up 可以幫助在「高電位」時抵抗喇叭線路的下拉負載
    // GPIO_InitStruct.Pull = GPIO_PULLUP;

    // 💡 增強點 3：設定為最高頻率 (High Speed)
    // 在 STM32 中，Speed 越高代表輸出驅動器的電流能力（Slew Rate）越強，越能對抗負載壓降
    // GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    // GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    
    // // 先拉低訊號，讓螢幕準備接收
    // HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
    // osDelay(500); 
    
    }

// /* 在切換函式檔案裡新增 */
// void Switch_GPIO_Back_To_UART2(UART_HandleTypeDef *huart) {
//     // 1. 強制把 PB3 的 MODER 設回 10 (Alternate Function)
//     // PB3 是第 3 號腳，對應 MODER 的 bit 6, 7
//     GPIOB->MODER &= ~(3U << (3 * 2)); 
//     GPIOB->MODER |=  (2U << (3 * 2)); 

//     // 2. 設定複用功能 (AFR)
//     // STM32F3 系列 UART2 在 PB3 通常是 AF7 (請根據手冊確認，一般 CubeMX 設好就不動)
//     // 如果你發現切換後還是沒資料，這段 AFR 設定才需要手動補
//     GPIOB->AFR[0] &= ~(0xFU << (3 * 4)); 
//     GPIOB->AFR[0] |=  (0x7U << (3 * 4)); 

//     // 3. 重新啟動 UART 硬體
//     HAL_UART_Init(huart);
//     huart->Instance->CR1 |= USART_CR1_UE; // 強制開啟使能
// }