#ifndef _BATTERY_H__
#define _BATTERY_H__

#ifdef __cplusplus
extern "C" {
#endif
#include <stdint.h>
#include "charger_bq25792.h"

#define BAT_HIGH_THRESHOLD 95
#define UPDATE_GAUGE_SOC_SEC 10
#define BAT_LOW_THRESHOLD 20
#define BAT_PROTECT_THRESHOLD 10
typedef enum {
  k_bat_level_full,
  k_bat_level_70_up,
  k_bat_level_70_to_30,
  k_bat_level_30_down,
  k_bat_num
} e_battery_level_t;

typedef enum {
  k_bat_normal_stat,
  k_bat_low_stat,
  k_bat_protect_stat
} e_bat_stat_t;

uint8_t get_battery_capacity();
uint8_t get_battery_level();
void enable_bat_led();
uint8_t is_bat_led_showing();
e_bat_stat_t get_bat_stat();
void check_charging_stat();

void enable_motion_mode_led ();
uint8_t is_motion_mode_led_showing();
uint8_t get_battery_healthy_state();
#ifdef __cplusplus
}
#endif
#endif /*_BATTERY_H__ */