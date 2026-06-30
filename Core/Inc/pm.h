#ifndef __PM_H__
#define __PM_H__

#include "stdint.h"

#define MPU_BTN_PWR_ON_HOLD_US 5000000

typedef enum {
  k_mpu_off,
  k_mpu_wait_pwr_off,
  k_mpu_booting,
  k_mpu_on,
  k_mpu_num
} e_mpu_stat;

void pm_runner();
void mpu_power_on();
e_mpu_stat get_mpu_stat();
#endif /* __PM_H__ */