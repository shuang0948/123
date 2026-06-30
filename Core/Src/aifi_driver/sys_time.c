/*
 * Created on Tue Dec 13 2022
 *
 * Author : A.Yeh
 * Copyright (c) 2022 AIFI
 */

#include "cmsis_os.h"
#include "sys_time.h"
#include "stm32f3xx_hal.h"
#include "battery.h"
#include "main.h"

float tck_div = 0;
uint32_t sys_time_ms = 0;
uint32_t sys_freq = 0;
uint32_t sys_tck = 0;

uint32_t get_sys_time_ms () {
  // 檢查是否在中斷服務程式(ISR)中被呼叫
  if (xPortIsInsideInterrupt()) {
    // 如果在 ISR 中，使用 ISR 安全的 API
    return xTaskGetTickCountFromISR();
  } else {
    // 如果在一般任務中，使用標準 API
    return xTaskGetTickCount();
  }
}

#define SEND_BAT_CAP_PERIOD_MS 1000
uint32_t send_bat_cap_time_ms = 0;
uint8_t en_send_bat_cap = 0;
uint8_t bat_cap_pulse_cnt = 0;

void sys_tick_cb_func() {
  
  if (get_sys_time_ms() - send_bat_cap_time_ms > SEND_BAT_CAP_PERIOD_MS) {
    send_bat_cap_time_ms = get_sys_time_ms();
    en_send_bat_cap = 1;
  }

  if (en_send_bat_cap && get_charging_stat() == k_chrg_stat_pogo_chrg) {
    if (++bat_cap_pulse_cnt == get_battery_capacity()*2) {
      bat_cap_pulse_cnt = 0;
      en_send_bat_cap = 0;
    }
    HAL_GPIO_TogglePin(UART2_DATA_GPIO_Port,UART2_DATA_Pin);
  }
}