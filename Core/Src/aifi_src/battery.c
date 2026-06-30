#include "aifi_task.h"
#include "../Inc/battery.h"
#include "../Inc/led_ws2812.h"
#include "fsm.h"
#include "../Inc/motion_engine.h"
#include "pwm_servo.h"

// 新增測試
#include "../UART_convert_GPIO.c"
#include "usart.h"

static uint8_t m_show_bat_led = 0;
static uint8_t m_show_motion_led = 0;
static uint8_t update_bat_cap_cnt = UPDATE_GAUGE_SOC_SEC;
static uint8_t m_bat_cap = 0;
static int16_t m_bat_curr = 0;
static e_battery_level_t m_bat_level = k_bat_level_30_down;
static e_bat_stat_t bat_status = 0;
static uint8_t m_bat_health = 0;

// 以下都為新增測試
volatile uint8_t g_uart_available = 1; // 1: 正常模式, 0: 充電模式
volatile uint8_t g_bat_val = 0;        // 給中斷脈衝用的電量數值
extern e_chrg_stat_t m_chrg_stat;
static uint8_t last_chrg_stat = 2; // 2: 未知, 1: 充電, 0: 未充
extern volatile uint8_t df_uart_busy;
extern DMA_HandleTypeDef hdma_usart2_tx; 
extern UART_HandleTypeDef huart2;
volatile extern uint8_t bat_cap_pulse_cnt;
volatile extern uint8_t en_send_bat_cap;
extern I2C_HandleTypeDef hi2c1;

void bat_task() {
    
    // 初始化 I2C
    MX_I2C1_Init();
    // GM_GPIO_Manual_Init();

    while(1) {
        // 1. 偵測充電狀態 (這裡假設你的 check_charging_stat 內部也是用 I2C 讀取)
        check_charging_stat();
        uint8_t current_chrg_stat = (get_charging_stat() == k_chrg_stat_pogo_chrg);
        
        // 2. 💡 關鍵修正 2：I2C 穩定性機制 (讀取前檢查，壞了就修)
        if (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY || __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY)) {
            HAL_I2C_DeInit(&hi2c1);
            MX_I2C1_Init(); 
            osDelay(5);
        }

        // 3. 讀取真實電量
        if (HAL_I2C_IsDeviceReady(&hi2c1, GAUGE_ADDRESS, 3, 10) == HAL_OK) {
            Gauge_updateSOC(&m_bat_cap);
        }

        // 4. 模式切換邏輯 (UART <-> GPIO Pulse)
        if (current_chrg_stat != last_chrg_stat) {
          update_charge_gpio(current_chrg_stat);
            if (current_chrg_stat) {
              Switch_UART2_To_GPIO_Generic();
              // 更新發送數值
              g_bat_val = m_bat_cap;
              bat_cap_pulse_cnt = 0;
              en_send_bat_cap = 1; // 啟動中斷噴波
              
              last_chrg_stat = 1;
            } else {
                // 【退出充電模式】
                // 恢復 UART2 配置，讓它能跟喇叭講話
                MX_USART2_UART_Init();
                last_chrg_stat = 0;
            }
        }

        // 5. 定期更新：充電中每秒連發，符合螢幕 5 次濾波邏輯
        if (last_chrg_stat == 1 && en_send_bat_cap == 0) {
            g_bat_val = m_bat_cap;
            bat_cap_pulse_cnt = 0;
            en_send_bat_cap = 1;
        }

    /*Update bat cap each 10 sec.*/
      if (++update_bat_cap_cnt > UPDATE_GAUGE_SOC_SEC) {
        Gauge_updateSOC(&m_bat_cap);
        Gauge_update_Healthy_state(&m_bat_health);

        if(m_bat_cap >= BAT_HIGH_THRESHOLD) {
          m_bat_level = k_bat_level_full;
        } else if(m_bat_cap < BAT_HIGH_THRESHOLD && m_bat_cap >= 70) {
          m_bat_level = k_bat_level_70_up;
        } else if(m_bat_cap < 70 && m_bat_cap >= 30) {
          m_bat_level = k_bat_level_70_to_30;
        } else {
          m_bat_level = k_bat_level_30_down;
        }
      }
    /*Show bat cap if ui recieve cmd 'B'.*/
    if (m_show_bat_led) {
      led_show_bat_level();
      m_show_bat_led = 0;
    }
    /*TMP solution: show motion mode if motion mode be changed*/
    if (m_show_motion_led) {
      led_show_motion_mode();
      m_show_motion_led = 0;
    }
    /*Checking Bat state*/
    if(m_bat_cap <= BAT_LOW_THRESHOLD && m_bat_cap > BAT_PROTECT_THRESHOLD) {
      bat_status = k_bat_low_stat;
    } else if (m_bat_cap <= BAT_PROTECT_THRESHOLD) {
      bat_status = k_bat_protect_stat;
    } else {
      bat_status = k_bat_normal_stat;
    }

    // if (get_bat_stat() == k_bat_low_stat) {
    //   insert_gravity_cmd(k_gravity_cmd_floating);
    // }
        osDelay(1000);
    }
}

static led_ctrl_t m_led = {
  .cmd_update = 0,
  .basic_color = {
    .r = 1,
    .g = 1,
    .b = 1,
  },
#if USE_BRIGHTNESS
  uint8_t light;
#else
  .light = {
      .r = 50,
      .g = 50,
      .b = 50
  },
#endif
};
static led_ctrl_rslt_t m_led_rslt = {
  .r = 0,
  .g = 0,
  .b = 0
};

// void check_charging_stat () {
//   Gauge_updateCurrent_mA(&m_bat_curr);
//   if (m_bat_curr > 0)
//   {
//     m_chrg_stat = k_chrg_stat_pogo_chrg;
//   }
//   else if (m_bat_curr < 0)
//   {
//     m_chrg_stat = k_chrg_stat_unplug;
//   }
// }

e_bat_stat_t get_bat_stat() {
  return bat_status;
}

void enable_bat_led() {
  m_show_bat_led = 1;
}

uint8_t is_bat_led_showing() {
  return m_show_bat_led;
}

void enable_motion_mode_led () {
  m_show_motion_led = 1;
}

uint8_t is_motion_mode_led_showing() {
  return m_show_motion_led;
}

uint8_t get_battery_capacity() {
  return m_bat_cap;
}

uint8_t get_battery_level() {
  return m_bat_level;
}

uint8_t get_battery_healthy_state() {
  return m_bat_health;
}

void led_show_bat_level() {
  switch (m_bat_level) {
    case k_bat_level_full: case k_bat_level_70_up: // green
      m_led.basic_color.r = 0;
      m_led.basic_color.g = 1;
      m_led.basic_color.b = 0;
      m_led.light.r = 0;
      m_led.light.g = 50;
      m_led.light.b = 0;
      break;
    case k_bat_level_70_to_30: //orange
      m_led.basic_color.r = 1;
      m_led.basic_color.g = 1;
      m_led.basic_color.b = 1;
      m_led.light.r = 100;
      m_led.light.g = 20;
      m_led.light.b = 0;
      break;
    case k_bat_level_30_down: //red
      m_led.basic_color.r = 1;
      m_led.basic_color.g = 0;
      m_led.basic_color.b = 0;
      m_led.light.r = 100;
      m_led.light.g = 0;
      m_led.light.b = 0;
      break;
  }
  m_led_rslt.r = m_led.basic_color.r*m_led.light.r;
  m_led_rslt.g = m_led.basic_color.g*m_led.light.g;
  m_led_rslt.b = m_led.basic_color.b*m_led.light.b;
  for (uint8_t i = 0; i<3; i++) {
    close_LED(AIFI_LEFT_EYES_ID);
    close_LED(AIFI_RIGHT_EYES_ID);
    WS2812_Send();
    osDelay(500);
    Set_LED(AIFI_LEFT_EYES_ID, m_led_rslt);
    Set_LED(AIFI_RIGHT_EYES_ID, m_led_rslt);
    Set_Brightness(30);
    WS2812_Send();
    osDelay(500);
  }

  m_led_rslt.r = 0;
  m_led_rslt.g = 50;
  m_led_rslt.b = 50;
  Set_LED(AIFI_LEFT_EYES_ID, m_led_rslt);
  Set_LED(AIFI_RIGHT_EYES_ID, m_led_rslt);
  Set_LED(AIFI_FIN_LED_ID, m_led_rslt);
  Set_LED(AIFI_BODY_LED1_ID, m_led_rslt);
  Set_LED(AIFI_BODY_LED2_ID, m_led_rslt);
  WS2812_Send();
  osDelay(500);
}

void led_show_motion_mode() {
  switch (get_motion_mode()) {
    case k_motion_active_mode: // k_led_purple
      m_led.basic_color.r = 1;
      m_led.basic_color.g = 0;
      m_led.basic_color.b = 1;
      m_led.light.r = 100;
      m_led.light.g = 0;
      m_led.light.b = 100;
      break;
    case k_motion_normal_mode: //k_led_blue
      m_led.basic_color.r = 0;
      m_led.basic_color.g = 0;
      m_led.basic_color.b = 1;
      m_led.light.r = 0;
      m_led.light.g = 0;
      m_led.light.b = 100;
      break;
    case k_motion_rest_mode: //k_led_light_blue
      m_led.basic_color.r = 0;
      m_led.basic_color.g = 1;
      m_led.basic_color.b = 1;
      m_led.light.r = 0;
      m_led.light.g = 100;
      m_led.light.b = 100;
      break;
  }
  m_led_rslt.r = m_led.basic_color.r*m_led.light.r;
  m_led_rslt.g = m_led.basic_color.g*m_led.light.g;
  m_led_rslt.b = m_led.basic_color.b*m_led.light.b;
  for (uint8_t i = 0; i<3; i++) {
    close_LED(AIFI_LEFT_EYES_ID);
    close_LED(AIFI_RIGHT_EYES_ID);
    WS2812_Send();
    osDelay(500);
    Set_LED(AIFI_LEFT_EYES_ID, m_led_rslt);
    Set_LED(AIFI_RIGHT_EYES_ID, m_led_rslt);
    Set_Brightness(30);
    WS2812_Send();
    osDelay(500);
  }

  m_led_rslt.r = 50;
  m_led_rslt.g = 50;
  m_led_rslt.b = 50;
  // Set_LED(AIFI_LEFT_EYES_ID, m_led_rslt);
  // Set_LED(AIFI_RIGHT_EYES_ID, m_led_rslt);
  Set_LED(AIFI_FIN_LED_ID, m_led_rslt);
  Set_LED(AIFI_BODY_LED1_ID, m_led_rslt);
  Set_LED(AIFI_BODY_LED2_ID, m_led_rslt);
  WS2812_Send();
  osDelay(500);
}