#include <stdlib.h>
#include "../Inc/lora_e32.h"
#include "usart.h"
#include "../Inc/battery.h"
#include "gauge_bq34z100g1.h"
#include "ir_proximity.h"
#include "fsm.h"
#include "../Src/lib/FLASH_PAGE_F1.h"
#include "../Inc/aifi_inc/ui.h"
#include <string.h>
#include <stdio.h>
#include "FreeRTOS.h"
#include "semphr.h"

extern UART_HandleTypeDef huart3;
extern SemaphoreHandle_t uart3_tx_sem;
extern SemaphoreHandle_t uart3_rx_sem;

#define LORA_STATION_ID_H 0x00
#define LORA_STATION_ID_L 0x00
#define LORA_STATION_CH   0x07

static char* p_sw_version = SW_VER;
static uint16_t LORA_ADDR = LORA_ID_DEFAULT;
static uint8_t LORA_CH = LORA_CHANNEL_DEFAULT;
static uint8_t has_been_registered = 0;

void lora_init () {

  uint32_t ee_lora_addr = 0;
  uint32_t ee_lora_ch = 0;
  
  eeprom_read_data(&ee_lora_addr,k_eeprom_id_lora_addr);
  eeprom_read_data(&ee_lora_ch,k_eeprom_id_lora_ch);

  if (ee_lora_addr == EEPROME_EMPTY_DATA) {
    lora_set_addr_ch(LORA_ADDR,LORA_CH);
  } else {
    LORA_ADDR = (uint16_t)ee_lora_addr;
    LORA_CH = (uint8_t)ee_lora_ch;
    lora_set_addr_ch((uint16_t)ee_lora_addr,(uint8_t)ee_lora_ch);
  }
}

void lora_set_ch (uint8_t ch) {

  lora_set_mode(k_lora_sleep_mode);
  uint8_t LORA_CMD[6] = {'\0'};
#if defined(EBYTE_170MHZ)
  LORA_CMD[0] = 0xC0; //header：LoRa set cmd
  LORA_CMD[1] = LORA_ADDR >> 8;   //high addr
  LORA_CMD[2] = LORA_ADDR & 0xFF; //low addr
  LORA_CMD[3] = 0x1B;
  LORA_CMD[4] = ch;
  LORA_CMD[5] = 0xC7;
#elif defined (EBYTE_433MHZ)
  LORA_CMD[0] = 0xC0; //header：LoRa set cmd
  LORA_CMD[1] = LORA_ADDR >> 8;   //high addr
  LORA_CMD[2] = LORA_ADDR & 0xFF; //low addr
  LORA_CMD[3] = 0x1A;
  LORA_CMD[4] = ch;
  LORA_CMD[5] = 0xC7;
#endif

  HAL_UART_Transmit(&huart3, LORA_CMD, sizeof(LORA_CMD), 100);
  lora_set_mode(k_lora_normal_mode);
}

void lora_set_addr_ch(uint16_t addr,uint8_t ch) {
  
  lora_set_mode(k_lora_sleep_mode);
  uint8_t LORA_CMD[6] = {'\0'};
#if defined(EBYTE_170MHZ)
  LORA_CMD[0] = 0xC0; //header：LoRa set cmd
  LORA_CMD[1] = addr >> 8;   //high addr
  LORA_CMD[2] = addr & 0xFF; //low addr
  LORA_CMD[3] = 0x1B;
  LORA_CMD[4] = ch;
  LORA_CMD[5] = 0xC7;
#elif defined (EBYTE_433MHZ)
  LORA_CMD[0] = 0xC0; //header：LoRa set cmd
  LORA_CMD[1] = addr >> 8;   //high addr
  LORA_CMD[2] = addr & 0xFF; //low addr
  LORA_CMD[3] = 0x1A;
  LORA_CMD[4] = ch;
  LORA_CMD[5] = 0xC7;
#endif
  HAL_UART_Transmit(&huart3, LORA_CMD, sizeof(LORA_CMD), 100);
  lora_set_mode(k_lora_normal_mode);
}

void lora_set_mode(e_lora_mode_t tar_mode) {
  
  uint8_t time_out_cnt = 0;
  uint8_t m0_pin_level = 0;
  uint8_t m1_pin_level = 0;
  
  while (is_lora_busy()) {
    if (++time_out_cnt > 100) return;
    osDelay(10);
  }

  switch (tar_mode) {
    case k_lora_normal_mode:
      m1_pin_level = 0;
      m0_pin_level = 0;
      break;
    case k_lora_wakeup_mode:
      m1_pin_level = 0;
      m0_pin_level = 1;
      break;
    case k_lora_power_saving_mode:
      m1_pin_level = 1;
      m0_pin_level = 0;
      break;
    case k_lora_sleep_mode:
      m1_pin_level = 1;
      m0_pin_level = 1;
      break;
  }
  HAL_GPIO_WritePin(LORA_M1_GPIO_Port, LORA_M1_Pin, m1_pin_level);
  HAL_GPIO_WritePin(LORA_M0_GPIO_Port, LORA_M0_Pin, m0_pin_level);
  while (is_lora_busy()) {
    if (++time_out_cnt > 100) return;
    osDelay(10);
  }
  osDelay(20);
}

uint8_t is_lora_busy() {
  if(HAL_GPIO_ReadPin(LORA_AUX_GPIO_Port,LORA_AUX_Pin)) {
    return 0;
  } else {
    return 1; // lora is busy
  }
}

#define LORA_RX_SIZE 2
static uint8_t rx_idx = 0;
uint8_t recieve_lora_inst() {
  uint8_t rx_inst_flag = 0;
  uint8_t rx_inst_data[LORA_RX_SIZE] = {0};
  rx_idx = 0;

  HAL_UART_Receive (&huart3, rx_inst_data, LORA_RX_SIZE, 10);

  while (rx_inst_data[rx_idx] && rx_idx<LORA_RX_SIZE) {

    if (rx_inst_data[rx_idx] == 'L') {
      if (rx_inst_data[++rx_idx] == 'E') {
        if (rx_inst_data[++rx_idx] == 'D') {
          if (rx_inst_data[++rx_idx] < k_led_custom_num) {
            insert_led_custom_mode(rx_inst_data[rx_idx]);
            rx_inst_flag = 1;
          }
        }
      }
    } else {
      rx_idx++;
    }
  }

  return rx_inst_flag;
}

remote_cmd_t receive_lora_cmd(uint8_t timeout) {

    uint8_t Rx_data[2] = {0};
    HAL_UART_Receive (&huart3, Rx_data, 2, timeout);

    remote_cmd_t cmd = k_btn_none;
    switch (Rx_data[0]) {
        case 'O': case 'o':
            cmd = k_btn_foward;
            break;
        case 'R': case 'r':
            cmd = k_btn_right;
            break;
        case 'L': case 'l':
            cmd = k_btn_left;
            break;
        case 'D': case 'd':
            cmd = k_btn_diving;
            break;
        case 'U': case 'u':
            cmd = k_btn_floating;
            break;
        case 'M': case 'm':
            cmd = k_btn_balance;
            break;
        case 'A':
            cmd = k_btn_enter_auto_mode;
            break;
        case 'a':
            cmd = k_btn_leave_auto_mode;
            break;
        case 'S': case 's':
            cmd = k_btn_switch_motion_mode;
            break;
        case 'B': case 'b':
            cmd = k_btn_show_bat_stat;
            break;
        case 'C': case 'c':
            cmd = k_btn_calibration_mode;
            break;
        case 'P': case 'p':
            cmd = k_btn_mpu_power_on;
            break;
        case 'X': case 'x':
            cmd = k_btn_none;
            break;
        case 'Y':
            cmd = k_sys_factory_gm_test;
            break;
        case 'y':
            cmd = k_sys_factory_js_test;
            break;
        case 'E':
            cmd = k_sys_factory_test_exist;
            break;
        case 'Q': case 'q':
            cmd = k_sys_query_lora_id;
            break;
        case 'I': case 'i':
            cmd = k_sys_query_aifi_info;
            break;
        case 'F': case 'f':
            cmd = k_sys_query_factory_info;
            break;
        case 'V': case 'v':
            cmd = k_sys_query_version_info;
            break;
        case 'T': case 't':
            cmd = k_sys_query_threshold_info;
            break;
        case 'Z':
            cmd = k_sys_reg_succ;
            break;
        case 'z':
            cmd = k_sys_reg_release;
            break;
        case 'K':
            insert_led_custom_mode(Rx_data[1]);
            break;
        default:
            cmd = k_btn_fault;
            break;
    }
    return cmd;
}

void lora_uart_off() {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = UART3_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(UART3_RX_GPIO_Port, &GPIO_InitStruct);
  HAL_GPIO_WritePin(UART3_RX_GPIO_Port, UART3_RX_Pin, GPIO_PIN_RESET);
}

int8_t lora_response_ack() {
  uint8_t ACK_MSG[6] = {'\0'};
  ACK_MSG[0] = LORA_STATION_ID_H;
  ACK_MSG[1] = LORA_STATION_ID_L;
  ACK_MSG[2] = 0x07;
  ACK_MSG[3] = '!';
  ACK_MSG[4] = ',';

  HAL_StatusTypeDef tx_rslt = HAL_UART_Transmit(&huart3, ACK_MSG, sizeof(ACK_MSG), 10);
  if (tx_rslt == HAL_OK) {
    return 0;
  } else {
    return -1;
  }
}

int8_t lora_response_info() {

  uint8_t bat_cap = get_battery_capacity();
  uint8_t bat_health = get_battery_healthy_state();
  int16_t bat_curr = 0;
  uint16_t bat_vol = 0;
  e_err_code_t error_code = fsm_get_error_code();
  e_opmode_t op_mode = fsm_get_opmode();
  uint8_t m_ctrl_stat = get_ctrl_stat();

  Gauge_updateVoltage_mv(&bat_vol);
  bat_vol /= 100;
  Gauge_updateCurrent_mA(&bat_curr);

  uint8_t INFO_MSG[60] = {'\0'};
  INFO_MSG[0] = LORA_STATION_ID_H;
  INFO_MSG[1] = LORA_STATION_ID_L;
  INFO_MSG[2] = LORA_STATION_CH;
  
  snprintf(INFO_MSG + 3, sizeof(INFO_MSG) - 3, "id,%d,,bc,%d,,bv,%d,,bma,%d,,err,%d,,op,%d,,ctrl,%d,,bh,%d \n\r",
   LORA_ADDR,bat_cap, bat_vol, bat_curr,error_code,op_mode,m_ctrl_stat,bat_health);

  HAL_StatusTypeDef tx_rslt = HAL_UART_Transmit(&huart3, INFO_MSG, sizeof(INFO_MSG), sizeof(INFO_MSG)*3);
  if (tx_rslt == HAL_OK) {
    return 0;
  } else {
    return -1;
  }
}

int8_t lora_response_factory_info() {

  uint8_t limit_stat = get_limit_stat();
  uint16_t gm_dis_ms[2] = {0};
  uint16_t ir_data[4] = {0};
  get_gm_distance_ms(gm_dis_ms);
  ir_data[k_ir_left] = IR_GetIR_DATA(k_ir_left);
  ir_data[k_ir_front] = IR_GetIR_DATA(k_ir_front);
  ir_data[k_ir_right] = IR_GetIR_DATA(k_ir_right);
  ir_data[k_ir_bottom] = IR_GetIR_DATA(k_ir_bottom);

  uint8_t INFO_MSG[60] = {'\0'};
  INFO_MSG[0] = LORA_STATION_ID_H;
  INFO_MSG[1] = LORA_STATION_ID_L;
  INFO_MSG[2] = LORA_STATION_CH;
  
  snprintf(INFO_MSG + 3, sizeof(INFO_MSG) - 3, "id,%d,,lmt,%d,,gm_fb,%d,%d,,ir_lfr,%d,%d,%d,,ir_b,%d\n\r",
   LORA_ADDR,limit_stat, gm_dis_ms[0], gm_dis_ms[1],ir_data[k_ir_left],ir_data[k_ir_front],ir_data[k_ir_right],ir_data[k_ir_bottom]);

  HAL_StatusTypeDef tx_rslt = HAL_UART_Transmit(&huart3, INFO_MSG, sizeof(INFO_MSG), sizeof(INFO_MSG)*3);
  if (tx_rslt == HAL_OK) {
    return 0;
  } else {
    return -1;
  }
}

void lora_send_version_info() {

  if (has_been_registered) return;

  uint8_t INFO_MSG[50] = {'\0'};
  
  INFO_MSG[0] = LORA_STATION_ID_H;
  INFO_MSG[1] = LORA_STATION_ID_L;
  INFO_MSG[2] = LORA_STATION_CH;
  
  snprintf(INFO_MSG + 3, sizeof(INFO_MSG) - 3, "id,%d,,sw_ver,%s\n\r",LORA_ADDR,p_sw_version);
  HAL_UART_Transmit(&huart3, INFO_MSG, sizeof(INFO_MSG), sizeof(INFO_MSG)*3);
}

void lora_send_thold_info() {

  uint8_t INFO_MSG[50] = {'\0'};
  INFO_MSG[0] = LORA_STATION_ID_H;
  INFO_MSG[1] = LORA_STATION_ID_L;
  INFO_MSG[2] = LORA_STATION_CH;

  snprintf(INFO_MSG + 3, sizeof(INFO_MSG) - 3, "id,%d,,ir_lfr_thold,%d,%d,%d\n\r", 
    LORA_ADDR, get_IR_thold(k_ir_left), get_IR_thold(k_ir_front), get_IR_thold(k_ir_right));
  HAL_UART_Transmit(&huart3, INFO_MSG, sizeof(INFO_MSG), sizeof(INFO_MSG)*3);

}

void set_register_flag (uint8_t en) {
  has_been_registered = en;
}

uint8_t get_register_stat () {
  return has_been_registered;
}

uint8_t get_lora_channel() {
  return LORA_CH;
}

void lora_send_ina_curr_info(uint16_t* curr_ma,uint16_t* max_curr_ma) {

  uint8_t INFO_MSG[50] = {'\0'};
  INFO_MSG[0] = LORA_STATION_ID_H;
  INFO_MSG[1] = LORA_STATION_ID_L;
  INFO_MSG[2] = LORA_STATION_CH;
  
  snprintf(INFO_MSG + 3, sizeof(INFO_MSG) - 3, "INA_curr(ma) %d (%d) / %d (%d) / %d (%d) \n\r",curr_ma[0],max_curr_ma[0],curr_ma[1],max_curr_ma[1],curr_ma[2],max_curr_ma[2]);
  HAL_UART_Transmit(&huart3, INFO_MSG, sizeof(INFO_MSG), sizeof(INFO_MSG)*3);
}