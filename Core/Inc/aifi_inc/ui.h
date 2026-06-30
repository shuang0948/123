/*
 * Created on Thu Mar 02 2023
 *
 * Author : A.Yeh
 * Copyright (c) 2023 AIFI
 */

#ifndef __UI_H__
#define __UI_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
typedef enum {
  k_fish_btn_l,
  k_fish_btn_r,
  k_fish_btn_num
} e_fish_btn_t;

typedef enum {
  k_fish_btn_evt_pwroff,
  k_fish_btn_evt_show_err,
  k_fish_btn_evt_change_motion,
  k_fish_btn_evt_automode,
  k_fish_btn_evt_sw_mode,
  k_fish_btn_evt_num
} e_fish_btn_event_t;

typedef enum {
  k_led_stat_light,
  k_led_stat_dark,
  k_led_stat_rest
} e_led_blink_stat_t;

typedef enum {
  k_led_custom_mode_none,
  k_led_custom_mode1,
  k_led_custom_mode2,
  k_led_custom_mode3,
  k_led_custom_mode4,
  k_led_custom_mode5,
  k_led_custom_num
} e_led_custom_mode;

typedef enum {
  k_pwr_off_src_water,
  k_pwr_off_src_btn,
  k_pwr_off_src_low_bat,
  k_pwr_off_src_chrg,
  k_pwr_off_src_num
} e_pwr_off_src;

uint8_t ui_get_boot_stat();
void enable_gm_factory_test (uint8_t en);
uint8_t get_ctrl_stat();
void insert_led_custom_mode (e_led_custom_mode tar_mode);
void power_off (e_pwr_off_src pwr_off_src);

/* 系統初始化完成旗標 (用於防止 ui_task 在初始化期間 blocking LoRa receive) */
void set_system_init_done(uint8_t done);
uint8_t is_system_init_done(void);

#endif