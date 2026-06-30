/*
  *Brief: This task handle all ui button recive process and led control.
  *Author: Alan Yeh 
*/
#include "aifi_task.h"
#include "led_ws2812.h"
#include "../Inc/motion_engine.h"
#include "../Inc/battery.h"
#include "../Inc/fsm.h"
#include "aifi_inc/aifi_config.h"
#include "../Inc/aifi_inc/qc_test.h"
#include "../Inc/aifi_inc/ui.h"
#include "../Src/lib/FLASH_PAGE_F1.h"
#include "pwm_servo.h"

#define UI_TASK_PERIOD_MS 10
#define UI_UART_RX_TIMEOUT_MS 100

static void lora_return_info (uint8_t cmd);
static void ui_led_handler();

static uint8_t led_show_err_stat = 1;

uint16_t btn_event_cnt_thold[k_fish_btn_evt_num] = {
  [k_fish_btn_evt_pwroff] = 2000/(UI_TASK_PERIOD_MS+0),
  [k_fish_btn_evt_show_err] = 200/(UI_TASK_PERIOD_MS+0),
  [k_fish_btn_evt_change_motion] = 500/(UI_TASK_PERIOD_MS+0),
  [k_fish_btn_evt_automode] = 2000/(UI_TASK_PERIOD_MS+0)
};
//---------RF module--------------
// SoftwareSerial mySerial(18, 19); // (TX, RX)
char Data[255];
remote_cmd_t mymessage_last = k_btn_num;
char * p_data;
double Data_RF[5];
//---------led control-----------
static led_ctrl_t m_led = {
  .cmd_update = 0,
  .basic_color = {
    .r = 0,
    .g = 1,
    .b = 1,
  },
#if USE_BRIGHTNESS
  uint8_t light;
#else
  .light = {
      .r = 0,
      .g = 50,
      .b = 50
  },
#endif
};

led_ctrl_rslt_t led_rslt = {
  .r = 0,
  .g = 0,
  .b = 0
};

led_ctrl_rslt_t LED_breathe_update() {
  led_ctrl_rslt_t led_data;
  static uint16_t cnt = 0;
  static int8_t d_cnt = 1;
  led_data.r = cnt;
  led_data.g = cnt;
  led_data.b = cnt;
  if (cnt == 255) d_cnt = -1;
  if (cnt == 0) d_cnt = 1;
  cnt += d_cnt;
  return led_data;
}

void ui_task() {

  srand((unsigned)time(NULL));

  while(1) {

    ui_led_handler();    

    /*work around solution : HAL UART recieve will block to long. cause ir trigger delay.*/
    if (fsm_get_opmode() != k_OP_AUTO_MODE) {
      btn_event_cnt_thold[k_fish_btn_evt_automode] = 1000/(UI_TASK_PERIOD_MS+UI_UART_RX_TIMEOUT_MS);
      btn_event_cnt_thold[k_fish_btn_evt_change_motion] = 500/(UI_TASK_PERIOD_MS+UI_UART_RX_TIMEOUT_MS);
      btn_event_cnt_thold[k_fish_btn_evt_pwroff] = 3000/(UI_TASK_PERIOD_MS+UI_UART_RX_TIMEOUT_MS);
      btn_event_cnt_thold[k_fish_btn_evt_show_err] = 200/(UI_TASK_PERIOD_MS+UI_UART_RX_TIMEOUT_MS);
      btn_event_cnt_thold[k_fish_btn_evt_sw_mode] = 100/(UI_TASK_PERIOD_MS+UI_UART_RX_TIMEOUT_MS);
      ui_remote_handler();
    } else {
      btn_event_cnt_thold[k_fish_btn_evt_automode] = 1000/(UI_TASK_PERIOD_MS);
      btn_event_cnt_thold[k_fish_btn_evt_change_motion] = 500/(UI_TASK_PERIOD_MS);
      btn_event_cnt_thold[k_fish_btn_evt_pwroff] = 3000/(UI_TASK_PERIOD_MS);
      btn_event_cnt_thold[k_fish_btn_evt_show_err] = 200/(UI_TASK_PERIOD_MS);
      btn_event_cnt_thold[k_fish_btn_evt_sw_mode] = 100/(UI_TASK_PERIOD_MS);
    }

    ui_btn_handler();
    
    osDelay(UI_TASK_PERIOD_MS);
  }
}

void LED_change_basic_color(e_led_color color) {
  if (color == k_led_random) {
    m_led.basic_color.r = rand()%2;
    m_led.basic_color.g = rand()%2;
    m_led.basic_color.b = rand()%2;
    if (!m_led.basic_color.r && !m_led.basic_color.g && !m_led.basic_color.b) {
      m_led.basic_color.r = 1;
      m_led.basic_color.g = 1;
      m_led.basic_color.b = 1;
    }
    m_led.light.r = 100;
    m_led.light.g = 100;
    m_led.light.b = 100;
  } else if (color == k_led_red) {
    m_led.basic_color.r = 1;
    m_led.basic_color.g = 0;
    m_led.basic_color.b = 0;
    m_led.light.r = 100;
  } else if (color == k_led_green) {
    m_led.basic_color.r = 0;
    m_led.basic_color.g = 1;
    m_led.basic_color.b = 0;
    m_led.light.g = 100;
  } else if (color == k_led_light_blue) {
    m_led.basic_color.r = 0;
    m_led.basic_color.g = 1;
    m_led.basic_color.b = 1;
    m_led.light.g = 50;
    m_led.light.b = 50;
  } else if (color == k_led_blue) {
    m_led.basic_color.r = 0;
    m_led.basic_color.g = 0;
    m_led.basic_color.b = 1;
    m_led.light.b = 100;
  } else if (color == k_led_white) {
    m_led.basic_color.r = 1;
    m_led.basic_color.g = 1;
    m_led.basic_color.b = 1;
    m_led.light.r = 100;
    m_led.light.g = 100;
    m_led.light.b = 100;
  } else if (color == k_led_yellow) {
    m_led.basic_color.r = 1;
    m_led.basic_color.g = 1;
    m_led.basic_color.b = 0;
    m_led.light.r = 100;
    m_led.light.g = 100;
  } else if (color == k_led_orange) {
    m_led.basic_color.r = 1;
    m_led.basic_color.g = 1;
    m_led.basic_color.b = 0;
    m_led.light.r = 100;
    m_led.light.g = 20;
  }  else if (color == k_led_purple) {
    m_led.basic_color.r = 1;
    m_led.basic_color.g = 0;
    m_led.basic_color.b = 1;
    m_led.light.r = 50;
    m_led.light.b = 50;
  } else if (color == k_led_none) {
    m_led.basic_color.r = 0;
    m_led.basic_color.g = 0;
    m_led.basic_color.b = 0;
  }
}

void led_cmd_update() {
  m_led.cmd_update = 1;
}

uint8_t led_calib_debounce = 0;
uint8_t led_low_bat_debounce = 0;
uint8_t led_bat_protect_debounce = 0;
uint8_t power_off_cnt = 0;
uint8_t led_chrg_breath_cnt = 0;
uint8_t led_chrg_inverse_flag = 0;

uint8_t led_error_stat_cnt = 0;
uint8_t led_period_cnt = 0;
e_led_blink_stat_t led_stat = k_led_stat_rest;

e_led_custom_mode m_led_custom_mode = k_led_custom_mode_none;
static uint16_t m_led_tck = 0;
void insert_led_custom_mode (e_led_custom_mode tar_mode) {
  m_led_custom_mode = tar_mode;
  m_led_tck = 0;
}

const static uint16_t m_led_period[k_led_custom_num] = {
  [k_led_custom_mode1] = 500,
  [k_led_custom_mode2] = 500,
  [k_led_custom_mode3] = 500,
  [k_led_custom_mode4] = 500,
  [k_led_custom_mode5] = 500
};

void led_custom_mode_control() {

  if (m_led_custom_mode == k_led_custom_mode1) {
    LED_change_basic_color(k_led_red);
  } else if (m_led_custom_mode == k_led_custom_mode2) {
    LED_change_basic_color(k_led_white);
  } else if (m_led_custom_mode == k_led_custom_mode3) {
    LED_change_basic_color(k_led_green);
  } else if (m_led_custom_mode == k_led_custom_mode4) {
    LED_change_basic_color(k_led_light_blue);
  } else if (m_led_custom_mode == k_led_custom_mode5) {
    LED_change_basic_color(k_led_purple);
  }

  if (++m_led_tck > m_led_period[m_led_custom_mode]) m_led_tck = 0;
  LED_control();
}

static void ui_led_handler() {

  e_opmode_t op_mode = fsm_get_opmode();
  e_chrg_stat_t chrg_stat = get_charging_stat();
  e_err_code_t err_code = fsm_get_error_code();

  // 在自動模式下，跳過電池和運動模式 LED 顯示檢查，因為自動模式需要實時響應 IR 觸發
  if (op_mode != k_OP_AUTO_MODE) {
    if (is_bat_led_showing()) return;
    if (is_motion_mode_led_showing()) return;
  }

   if (chrg_stat == k_chrg_stat_pogo_chrg) {

    if (led_chrg_breath_cnt == 100) led_chrg_inverse_flag = 0;
    else if (led_chrg_breath_cnt == 0) led_chrg_inverse_flag = 1;

    if (led_chrg_inverse_flag) {
      led_chrg_breath_cnt += 1;
    } else {
      led_chrg_breath_cnt -= 1;
    }

    if (get_battery_level() >= k_bat_level_30_down) {
      LED_change_basic_color(k_led_red);
      m_led.light.r = led_chrg_breath_cnt;
    } else if (get_battery_level() >= k_bat_level_70_to_30) {
      LED_change_basic_color(k_led_orange);
      m_led.light.r = led_chrg_breath_cnt;
      m_led.light.g = led_chrg_breath_cnt/5;
    } else if (get_battery_level() == k_bat_level_70_up) {
      LED_change_basic_color(k_led_green);
      m_led.light.g = led_chrg_breath_cnt;
    } else if (get_battery_level() == k_bat_level_full) {
      LED_change_basic_color(k_led_green);
      m_led.light.g = 100;
    }
    LED_control();
  } else if (m_led_custom_mode != k_led_custom_mode_none) {

      led_custom_mode_control();

  } else if (err_code != k_ERROR_NONE && led_show_err_stat) {
    //task period 20ms
    switch (led_stat) {
      case k_led_stat_light:
        if (++led_period_cnt > 10) { // light 200ms
          led_period_cnt = 0;
          if (++led_error_stat_cnt >= err_code) {
            led_error_stat_cnt = 0;
            led_stat = k_led_stat_rest;
            led_show_err_stat = 0;
          } else {
            led_stat = k_led_stat_dark;
          }
        }
        LED_change_basic_color(k_led_yellow);
        break;
      case k_led_stat_dark:
        if (++led_period_cnt > 10) { // dark 200ms
          led_period_cnt = 0;
          led_stat = k_led_stat_light;
        }
        LED_change_basic_color(k_led_none);
        break;
      case k_led_stat_rest:
        if (++led_period_cnt > 100) { // rest 2 sec
          led_period_cnt = 0;
          led_stat = k_led_stat_light;
        }
        LED_change_basic_color(k_led_none);
        break;
    }

    LED_control();
  } else if (get_bat_stat() == k_bat_low_stat) {

    led_low_bat_debounce++;
    if (led_low_bat_debounce < 50) {
      LED_change_basic_color(k_led_red);
    } else if (led_low_bat_debounce < 100) {
      LED_change_basic_color(k_led_none);
    } else {
      led_low_bat_debounce = 0;
    }
    LED_control();

  } else if (op_mode == k_OP_CALIBRATION_MODE) {
    led_calib_debounce++;
    
    if (led_calib_debounce < 50) {
      if (ir_get_calib_stat() == k_ir_calib_idle) {
        LED_change_basic_color(k_led_blue);
      } else if (ir_get_calib_stat() == k_ir_calib_processing) {
        LED_change_basic_color(k_led_red);
        led_calib_debounce = 0;
      }
    } else if (led_calib_debounce < 100) {
      LED_change_basic_color(k_led_none);
    } else {
      led_calib_debounce = 0;
    }
    LED_control();
  } else if (get_bat_stat() == k_bat_protect_stat) {
    
    led_bat_protect_debounce++;
    if (led_bat_protect_debounce < 30) {
      LED_change_basic_color(k_led_red);
    } else if (led_bat_protect_debounce < 60) {
      LED_change_basic_color(k_led_none);
    } else {
      power_off_cnt++;
      led_bat_protect_debounce = 0;
    }
    if (power_off_cnt >= 10) {
      power_off(k_pwr_off_src_low_bat);
    }
    LED_control();

  } else if (op_mode == k_OP_AUTO_MODE) {
// IR LED TEST
    if (get_ir_trigg_stat(k_ir_front) || get_ir_trigg_stat(k_ir_left) ||  get_ir_trigg_stat(k_ir_right)) {
      LED_change_basic_color(k_led_red);
    } else {
      LED_change_basic_color(k_led_white);
    }
    LED_control();
    return;
//TEST END
  } else {
    if (is_bat_led_showing()) {
      m_led.cmd_update = 1;
      return;
    }
#if(LED_BREATH_MODE == 1)
    if(++light>45) {
      LED_change_basic_color(k_led_random);
      light = 0;
    }
    LED_control();
#else

    if(m_led.cmd_update) {
      m_led.cmd_update = 0;
      LED_control();
    }
#endif
  }
}

void LED_control() {
#if (LED_BREATH_MODE == 1)
  Set_LED(AIFI_LEFT_EYES_ID,r,g,b);
  Set_LED(AIFI_RIGHT_EYES_ID,r,g,b);
  if (btn_trigger_on == 0) {
    switch (limit_sw_stat)
    {
    case k_limit_sw_front:
      Set_LED(AIFI_TAIL_LED1_ID, 1, 0, 0);
      Set_LED(AIFI_TAIL_LED2_ID, 1, 0, 0);
      break;

    case k_limit_sw_back:
      Set_LED(AIFI_TAIL_LED1_ID, 0, 0, 1);
      Set_LED(AIFI_TAIL_LED2_ID, 0, 0, 1);
      break;

    default:
      Set_LED(AIFI_TAIL_LED1_ID, r, g, b);
      Set_LED(AIFI_TAIL_LED2_ID, r, g, b);
      break;
    }
  } else {
    Set_LED(AIFI_TAIL_LED1_ID, 100, 0, 100);
    Set_LED(AIFI_TAIL_LED2_ID, 100, 0, 100);   
  }
  Set_Brightness(light);
  WS2812_Send();
#else
  led_rslt.r = m_led.basic_color.r*m_led.light.r;
  led_rslt.g = m_led.basic_color.g*m_led.light.g;
  led_rslt.b = m_led.basic_color.b*m_led.light.b;
  Set_LED(AIFI_LEFT_EYES_ID, led_rslt);
  Set_LED(AIFI_RIGHT_EYES_ID, led_rslt);
  if (get_charging_stat() == k_chrg_stat_pogo_chrg || m_led_custom_mode != k_led_custom_mode_none) {
    Set_LED(AIFI_BODY_LED1_ID, led_rslt);
    Set_LED(AIFI_BODY_LED2_ID, led_rslt);
    Set_LED(AIFI_FIN_LED_ID, led_rslt);
  }
  // Set_Brightness(30);
  WS2812_Send();
#endif
}

//---------power on/off process---------
#define UI_TASK_DUTY_IN_POWER_OFF_MS (20)
uint8_t boot_status = 1;
uint8_t btn_trigger_on = 0; //default high
static uint8_t btn_trigger_flag = 0;

/* 系統初始化完成旗標：初始化期間禁止 ui_task 進行 blocking LoRa receive */
static volatile uint8_t system_init_done = 0;
void set_system_init_done(uint8_t done) { system_init_done = done; }
uint8_t is_system_init_done(void) { return system_init_done; }

void power_off(e_pwr_off_src pwr_off_src) {
  
  uint32_t reset_flag = 0;
  uint32_t m_gm_move_times = 0;

  if (pwr_off_src == k_pwr_off_src_water) {
    for (uint8_t i = 0;i < 20; i++) {
      if (i % 2 ==0) {
        LED_change_basic_color(k_led_yellow);
      } else {
        LED_change_basic_color(k_led_none);
      }
      LED_control();
      osDelay(100);
    }
  }

  pmic_setting(k_buck_2,k_buck_disable);
  pmic_setting(k_buck_3,k_buck_disable);
  pmic_setting(k_buck_4,k_buck_disable);
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  m_led_custom_mode = k_led_custom_mode_none;
#if (CHARGING_EFF_TEST == 0)
  lora_uart_off();
#endif
  boot_status = 0;
  fsm_set_opmode(k_OP_IDLE_MODE);
  fsm_set_error_code(k_ERROR_NONE);
  
  eeprom_read_data(&reset_flag,k_eeprom_id_pogo_chrg_rest_flag);
  if (reset_flag == 0xFFFFFFFF) {
    reset_flag = 0;
  } else if (reset_flag) {
    /*record the number of gravity motor move times in flash.*/
    eeprom_read_data(&m_gm_move_times,k_eeprom_id_gm_move_times);
    m_gm_move_times += gm_get_move_times();
    eeprom_write_data(&m_gm_move_times,k_eeprom_id_gm_move_times);
  }

  while(1) {

    HAL_GPIO_WritePin(JOINT_MOTOR_PWR_EN_GPIO_Port, JOINT_MOTOR_PWR_EN_Pin, GPIO_PIN_RESET); // servo power off
    if (get_charging_stat() == k_chrg_stat_pogo_chrg) {
      
      if (reset_flag) {
        reset_flag = 0;
        eeprom_write_data(&reset_flag,k_eeprom_id_pogo_chrg_rest_flag);
        NVIC_SystemReset();
      }

      if (pmic_buck_stat(k_buck_1) == k_buck_disable) {
        pmic_setting(k_buck_1, k_buck_enable);
      }
      ui_led_handler();
#if (CHARGING_EFF_TEST == 1)
      if(!is_lora_busy()) {
        remote_cmd_t cmd = receive_lora_cmd();
        lora_return_info(cmd);
      }
#endif
    } else if (get_charging_stat() == k_chrg_stat_unplug) {

      if (!reset_flag) {
        reset_flag = 1;
        eeprom_write_data(&reset_flag,k_eeprom_id_pogo_chrg_rest_flag);
      }

      if (pmic_buck_stat(k_buck_1) == k_buck_enable) {
        pmic_setting(k_buck_1, k_buck_disable);
      }

      if (get_battery_capacity() <= BAT_PROTECT_THRESHOLD) { 
        //if battery capacity lower than 10 % MCU will enter stanby mode,prevent charger IC damage.
        HAL_PWR_EnterSTANDBYMode();
      } else {
        HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
      }
    }
    osDelay(UI_TASK_DUTY_IN_POWER_OFF_MS);
  }
}

uint8_t btn_trigger_stat[k_fish_btn_num] = {0};
uint16_t btn_trigger_cnt[k_fish_btn_num] = {0};
uint8_t ctrl_stat = 0; // ctrl_stat is means whether central station need to control this fish,

uint8_t get_ctrl_stat () {
  return ctrl_stat;
}

void set_ctrl_stat (uint8_t stat) {
  ctrl_stat = stat;
}

static uint8_t ready_to_switch_mode = 0;
static uint8_t detect_btn_release_after_boot = 1;
void ui_btn_handler() {

  if (get_charging_stat() == k_chrg_stat_pogo_chrg) {
    power_off(k_pwr_off_src_chrg);
  }

  //if right eyes not release after booting,skip btn handler.
  if (detect_btn_release_after_boot == 1) {
    if (GPIO_PIN_RESET == HAL_GPIO_ReadPin(EYE_R_GPIO_Port,EYE_R_Pin)) { //triggered
      return;
    } else { //release
      detect_btn_release_after_boot = 0;
    }
  }
  
  if (GPIO_PIN_RESET == HAL_GPIO_ReadPin(EYE_R_GPIO_Port,EYE_R_Pin)) btn_trigger_cnt[k_fish_btn_r]++;
  else btn_trigger_cnt[k_fish_btn_r] = 0;
  if (GPIO_PIN_RESET == HAL_GPIO_ReadPin(EYE_L_GPIO_Port,EYE_L_Pin)) btn_trigger_cnt[k_fish_btn_l]++;
  else btn_trigger_cnt[k_fish_btn_l] = 0;

  if (btn_trigger_cnt[k_fish_btn_r] > btn_event_cnt_thold[k_fish_btn_evt_sw_mode]) {
    ready_to_switch_mode = 1;
  }

  if ((fsm_get_opmode() == k_OP_AUTO_MODE)
  && btn_trigger_cnt[k_fish_btn_l] > btn_event_cnt_thold[k_fish_btn_evt_show_err] 
  && btn_trigger_cnt[k_fish_btn_r] > btn_event_cnt_thold[k_fish_btn_evt_show_err] 
  && !is_motion_mode_led_showing()) {
    btn_trigger_cnt[k_fish_btn_l] = 0;
    btn_trigger_cnt[k_fish_btn_r] = 0;

    //change motion mode and set led color
    e_motion_mode_t motion_mode = get_motion_mode();
    if (++motion_mode == k_motion_mode_num) motion_mode = k_motion_active_mode;
    set_motion_mode(motion_mode);
    enable_motion_mode_led ();
  } else if (fsm_get_opmode() != k_OP_AUTO_MODE && btn_trigger_cnt[k_fish_btn_l] > btn_event_cnt_thold[k_fish_btn_evt_show_err] 
  && btn_trigger_cnt[k_fish_btn_r] > btn_event_cnt_thold[k_fish_btn_evt_show_err]) {
    btn_trigger_cnt[k_fish_btn_l] = 0;
    btn_trigger_cnt[k_fish_btn_r] = 0;
    led_show_err_stat = 1;
  } 
  else if (btn_trigger_cnt[k_fish_btn_r] > btn_event_cnt_thold[k_fish_btn_evt_pwroff]) {
    //just for turtle B
    btn_trigger_cnt[k_fish_btn_l] = 0;
    btn_trigger_cnt[k_fish_btn_r] = 0;
    power_off(k_pwr_off_src_btn);
  } else if (ready_to_switch_mode && btn_trigger_cnt[k_fish_btn_r] == 0) {
    ready_to_switch_mode = 0;
    if (fsm_get_opmode() == k_OP_AUTO_MODE) {
      fsm_set_opmode(k_OP_MANUAL_MODE);
      change_foot_motion(k_motion_none);
      insert_gravity_cmd(k_gravity_cmd_balance);
      set_avoid_motion_done(1);
      set_ctrl_stat(0);
    } else if (fsm_get_opmode() != k_OP_AUTO_MODE) {
      fsm_set_opmode(k_OP_AUTO_MODE);
      drama_index = 0;
      para_reflash = true;
      set_ctrl_stat(1);
    }
  }
}

uint8_t ui_get_boot_stat() {
  return boot_status;
}

void ui_remote_handler() {

  /* 驗證推論：初始化未完成前，跳過 100ms blocking UART receive，
   * 避免 UI_Task (AboveNormal) 搶佔 sensor_task 的 I2C 操作導致 timeout */
  if (!is_system_init_done()) return;

  if(is_lora_busy()) return;

  remote_cmd_t cmd = receive_lora_cmd(UI_UART_RX_TIMEOUT_MS);
  if (cmd == k_btn_fault) return;

  /*dealing cmd from remote controller*/
  if (mymessage_last != cmd || cmd == k_btn_none) {
    mymessage_last = cmd;

    switch (cmd) {
      case k_btn_left: //轉彎動作 turning left action
        {
          if (fsm_get_opmode() == k_OP_CALIBRATION_MODE) {
            start_calib_ir(k_ir_left);
          } else {
            change_foot_motion(k_motion_turn_left);
          }
        }
        break;

      case k_btn_right: //轉彎動作 turning right action
        {
          if (fsm_get_opmode() == k_OP_CALIBRATION_MODE) {
            start_calib_ir(k_ir_right);
          } else {
            change_foot_motion(k_motion_turn_right);
          }
        }
        break;

      case k_btn_foward: //直線動作 straight action
        {
          if (fsm_get_opmode() == k_OP_CALIBRATION_MODE) {
            start_calib_ir(k_ir_front);
          } else {
            change_foot_motion(k_motion_go_straight);
          }
        }
        break;

      case k_btn_switch_motion_mode: { 
          //change motion mode and set led color
          e_motion_mode_t motion_mode = get_motion_mode();
          if (++motion_mode == k_motion_mode_num) motion_mode = k_motion_active_mode;
          set_motion_mode_to_eeprome(motion_mode);
          enable_motion_mode_led ();
        }
        break;
      case k_btn_none: { //回傳內部狀態並復歸到初始狀態
          
          if (fsm_get_opmode() == k_OP_AUTO_MODE) break; 
            //-----------Tail initial---------
            change_foot_motion(k_motion_none);
            pwm_servo_move_to_deg(ID1, 0);
            pwm_servo_move_to_deg(ID2, 0);
        }
        break;
      case k_btn_diving:
        {
          insert_gravity_cmd(k_gravity_cmd_diving);
        }
        break;
      case k_btn_balance:
        {
          insert_gravity_cmd(k_gravity_cmd_balance);
        }
        break;
      case k_btn_floating:
        {
          insert_gravity_cmd(k_gravity_cmd_floating);
        }
        break;
      case k_btn_enter_auto_mode: // IR
        {
          if (get_bat_stat() == k_bat_low_stat) break;
          if (fsm_get_opmode() == k_OP_CALIBRATION_MODE) break;
          if (fsm_get_opmode() == k_OP_WALL_MODE) break;
          if (fsm_get_opmode() == k_OP_AUTO_MODE) break;
            insert_gravity_cmd(k_gravity_cmd_diving);
            fsm_set_opmode(k_OP_AUTO_MODE);
            drama_index = 0;//random(drama_num);
            para_reflash = true;
        } break;
      case k_btn_leave_auto_mode:
        {
          if(fsm_get_opmode() != k_OP_AUTO_MODE) break;
            fsm_set_opmode(k_OP_MANUAL_MODE);
            change_foot_motion(k_motion_none);
            pwm_servo_move_to_deg(ID1, 0);
            pwm_servo_move_to_deg(ID2, 0);
            insert_gravity_cmd(k_gravity_cmd_balance);
            set_avoid_motion_done(1);
        } break;
      case k_btn_show_bat_stat: //query battery capacity status
        {
          if (fsm_get_opmode() == k_OP_CALIBRATION_MODE) break;
          enable_bat_led();
        } break;
      case k_btn_calibration_mode: //switch to ir calibration mode
        {
          if (get_bat_stat() == k_bat_low_stat || fsm_get_opmode() == k_OP_AUTO_MODE) break;
          if(fsm_get_opmode() == k_OP_CALIBRATION_MODE) {
            fsm_set_opmode(k_OP_MANUAL_MODE);
            LED_change_basic_color(k_led_white);
            m_led.cmd_update = 1;
          } else {
            fsm_set_opmode(k_OP_CALIBRATION_MODE);
          }
        } break;
      case k_btn_mpu_power_on: //mpu power on
        {
          mpu_power_on();
        } break;
      case k_sys_factory_js_test:
        {
          fsm_set_opmode(k_OP_FACTORY_TEST_MODE);
          enable_js_factory_test(1);
        } break;
      case k_sys_factory_gm_test:
        {
          fsm_set_opmode(k_OP_FACTORY_TEST_MODE);
          enable_gm_factory_test(1);
        } break;
      case k_sys_factory_test_exist:
        {
          fsm_set_opmode(k_OP_MANUAL_MODE);
          enable_js_factory_test(0);
          enable_gm_factory_test(0);
          pwm_servo_move_to_deg(ID1, 0);
          pwm_servo_move_to_deg(ID2, 0);
          insert_gravity_cmd(k_gravity_cmd_balance);
        } break;
    }
  }
  lora_return_info(cmd);
}

static void lora_return_info (uint8_t cmd) {
  /*dealing cmd from lora station*/
  switch (cmd)
  {
  case k_sys_query_lora_id:
    {
      lora_response_ack();
    } break;
  case k_sys_query_aifi_info:
    {
      lora_response_info();
    } break;
  case k_sys_query_factory_info:
    {
      lora_response_factory_info();
    } break;
  case k_sys_query_version_info:
    {
      lora_send_version_info();
    } break;
  case k_sys_query_threshold_info:
    {
      lora_send_thold_info();
    } break;
  case k_sys_reg_succ:
    {
      set_register_flag(1);
      LED_change_basic_color(k_led_white);
      m_led.cmd_update = 1;
    } break;
  case k_sys_reg_release:
    {
      set_register_flag(0);
    } break;
  default:
    break;
  }
}