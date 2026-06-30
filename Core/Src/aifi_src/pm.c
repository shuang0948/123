#include "../Inc/pm.h"
#include "pmic_mps2039.h"
#include "battery.h"
#include "../Inc/fsm.h"
#include "main.h"
#include "cmsis_os.h"

static uint8_t m_en_mpu_proc = 0;
static uint64_t m_mpu_en_start_tick = 0;
static e_mpu_stat m_mpu_stat = k_mpu_off;

void pm_runner() {

  uint64_t m_curr_time_tck = osKernelSysTick();

  /*power control*/
  // if (get_bat_stat() == k_bat_low_stat && pmic_buck_stat(k_buck_3) == k_buck_enable) {
  //   pmic_setting(k_buck_3,k_buck_disable); // close ir sensor
  // } else if (get_bat_stat() == k_bat_normal_stat && pmic_buck_stat(k_buck_3) == k_buck_disable) {
  //   pmic_setting(k_buck_3,k_buck_enable); //resume buck stat
  // }

  /*mpu power on process*/
  if (fsm_get_opmode() != k_OP_CALIBRATION_MODE && m_en_mpu_proc == 1) {
    if (get_mpu_stat() == k_mpu_off) {
      HAL_GPIO_WritePin(MPU_PKEY_GPIO_Port, MPU_PKEY_Pin, GPIO_PIN_RESET);
      m_mpu_en_start_tick = m_curr_time_tck;
      change_mpu_stat(k_mpu_booting);
    } else if (get_mpu_stat() == k_mpu_booting) {
      if(m_curr_time_tck - m_mpu_en_start_tick > osKernelSysTickMicroSec(MPU_BTN_PWR_ON_HOLD_US)) {
        HAL_GPIO_WritePin(MPU_PKEY_GPIO_Port, MPU_PKEY_Pin, GPIO_PIN_SET);
        // change_mpu_stat(k_mpu_on);
        change_mpu_stat(k_mpu_off); //tmp for LUKE test
        m_en_mpu_proc = 0;
      }
    }
  }

}

void mpu_power_on() {
  m_en_mpu_proc = 1;
}

void change_mpu_stat(e_mpu_stat tar_stat) {
  m_mpu_stat = tar_stat;
}

e_mpu_stat get_mpu_stat() {
  return m_mpu_stat;
}