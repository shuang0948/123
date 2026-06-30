#ifndef __LORA_E32_H__
#define __LORA_E32_H__

#include <stdint.h>


typedef enum {
  k_lora_normal_mode,
  k_lora_wakeup_mode,
  k_lora_power_saving_mode,
  k_lora_sleep_mode,
  k_lora_mode_num
} e_lora_mode_t;

typedef enum {
    k_btn_foward,
    k_btn_left,
    k_btn_right,
    k_btn_diving,
    k_btn_floating,
    k_btn_balance,
    k_btn_enter_auto_mode,
    k_btn_leave_auto_mode,
    k_btn_enter_test_mode,
    k_btn_leave_test_mode,
    k_btn_switch_motion_mode,
    k_btn_show_bat_stat,
    k_btn_calibration_mode,
    k_btn_mpu_power_on,
    k_btn_none,
    k_btn_fault,
    k_sys_factory_gm_test,
    k_sys_factory_js_test,
    k_sys_factory_test_exist,
    k_sys_query_lora_id,
    k_sys_query_aifi_info,
    k_sys_query_factory_info,
    k_sys_query_version_info,
    k_sys_query_threshold_info,
    k_sys_reg_succ,
    k_sys_reg_release,
    k_btn_num
} remote_cmd_t;

remote_cmd_t receive_lora_cmd(uint8_t timeout);
int8_t lora_response_ack();
uint8_t is_lora_busy();
void lora_uart_off();
int8_t lora_response_info();
int8_t lora_response_factory_info();
void lora_set_mode(e_lora_mode_t tar_mode);
void lora_send_version_info();
void lora_send_thold_info();
void set_register_flag (uint8_t en);
uint8_t get_register_stat ();
void lora_set_ch (uint8_t ch);
void lora_set_addr_ch(uint16_t addr,uint8_t ch);
uint8_t get_lora_channel();
void lora_send_ina_curr_info(uint16_t* curr_ma,uint16_t* max_curr_ma);
void lora_send_imu_info(float* gyro_data);
#endif /*__LORA_E32_H__*/