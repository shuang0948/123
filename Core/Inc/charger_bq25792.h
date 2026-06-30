#ifndef _CHARGER_BQ25792_H__
#define _BATTERY_H__

#ifdef __cplusplus
extern "C" {
#endif
#include <stdint.h>
#include "main.h"
#include "cmsis_os.h"

extern I2C_HandleTypeDef hi2c1;

typedef enum {
  k_chrg_stat_unplug,
  k_chrg_stat_pogo_chrg,
  k_chrg_stat_wirless_chrg
} e_chrg_stat_t;

void Charger_set_curr_limit_mA(uint16_t curr_limit);
void Charger_wdg_unlock();
void Charger_wdg_lock();
void Charger_init ();
void update_Charger_vbus_present_stat();
e_chrg_stat_t get_charging_stat();
#ifdef __cplusplus
}
#endif
#endif /*_CHARGER_BQ25792_H__ */