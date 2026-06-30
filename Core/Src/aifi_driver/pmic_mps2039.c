#include "pmic_mps2039.h"
#include "battery.h"
#include "main.h"
#include "fsm.h"

extern I2C_HandleTypeDef hi2c1;
uint8_t config_buf[30] = {0};
static e_buck_stat_t m_buck_stat[k_buck_num] = {0};

/*
Brief: 
 1.init pmic output, vo1,vo4 = 5v / vo2,vo3 = 3.3V
 2.set power switching frequency to 1600kHz
*/
uint8_t pmic_init() {

/*Buck1~4 Vref&Vout_select*/
	config_buf[0] = PMIC_BUCK1_VOUT_REG;
	config_buf[1] = PMIC_VOUT_SETTING_5V;
	config_buf[2] = PMIC_BUCK2_VOUT_REG;
	config_buf[3] = PMIC_VOUT_SETTING_3V3;
	config_buf[4] = PMIC_BUCK3_VOUT_REG;
	config_buf[5] = PMIC_VOUT_SETTING_5V;
	config_buf[6] = PMIC_BUCK4_VOUT_REG;
	config_buf[7] = PMIC_VOUT_SETTING_5V;
/*Buck1~4 other setting*/
	config_buf[8] = PMIC_BUCK1_OTHER_SET_REG;
	config_buf[9] = PMIC_BUCK1_OTHER_SET_DATA;
	config_buf[10] = PMIC_BUCK2_OTHER_SET_REG;
	config_buf[11] = PMIC_BUCK2_OTHER_SET_DATA;
	config_buf[12] = PMIC_BUCK3_OTHER_SET_REG;
	config_buf[13] = PMIC_BUCK3_OTHER_SET_DATA;
	config_buf[14] = PMIC_BUCK4_OTHER_SET_REG;
	config_buf[15] = PMIC_BUCK4_OTHER_SET_DATA;
/*Buck1~4 soft start setting*/
	config_buf[16] = PMIC_BUCK1_SOFT_START_REG;
	config_buf[17] = PMIC_BUCK1_SOFT_START_DATA;
	config_buf[18] = PMIC_BUCK2_SOFT_START_REG;
	config_buf[19] = PMIC_BUCK2_SOFT_START_DATA;
	config_buf[20] = PMIC_BUCK3_SOFT_START_REG;
	config_buf[21] = PMIC_BUCK3_SOFT_START_DATA;
	config_buf[22] = PMIC_BUCK4_SOFT_START_REG;
	config_buf[23] = PMIC_BUCK4_SOFT_START_DATA;
	/*System1*/
	config_buf[24] = PMIC_SYSTEM1_REG;
	config_buf[25] = PMIC_SYSTEM1_DATA;
	/*System2*/
	config_buf[26] = PMIC_SYSTEM2_REG;
	config_buf[27] = PMIC_SYSTEM2_DATA;
	/*System3*/
	config_buf[28] = PMIC_SYSTEM3_REG;
	config_buf[29] = PMIC_SYSTEM3_DATA;

	HAL_StatusTypeDef i2c_write_result = HAL_ERROR;
	uint8_t pmic_addr = PMIC_SLAVE_ADDR << 1;
	// Write config into PMIC register
	for (uint8_t i = 0; i < 26; i = i + 2) {
		i2c_write_result = HAL_I2C_Master_Transmit(&hi2c1, pmic_addr, &config_buf[i], 2,
		HAL_MAX_DELAY);
		HAL_Delay(100); //use HAL lib because this init be called in main()
		if(i2c_write_result == HAL_ERROR) {
      fsm_set_error_code(K_ERROR_PMIC_SETTING);
      break;
    }
	}

  for (uint8_t j = 0; j < k_buck_num; j++) {
    m_buck_stat[j] = k_buck_enable;
  }

	return i2c_write_result;
}

/*
Brief: enable/disable any buck's output.(except buck2)
*/
uint8_t pmic_setting(e_pmic_buck_t buck, e_buck_stat_t stat)
{
	if(buck == k_buck_2) return 0; //buck 2 is stm32 power
  if (m_buck_stat[buck] == stat) return 0;

	uint8_t buck_ctrl_mask = 0x00;
	HAL_StatusTypeDef i2c_write_result = HAL_ERROR;
	uint8_t pmic_addr = PMIC_SLAVE_ADDR << 1;

	if (stat == k_buck_enable)	{		
		buck_ctrl_mask = 0x01 << (7-buck);
		config_buf[25] |= buck_ctrl_mask;
	} else if (stat == k_buck_disable) {
		buck_ctrl_mask = ~(0x01 << (7-buck));
		config_buf[25] &= buck_ctrl_mask;
	}
	i2c_write_result = HAL_I2C_Master_Transmit(&hi2c1, pmic_addr, &config_buf[24], 2,
	HAL_MAX_DELAY);
	osDelay(100);

  if (i2c_write_result == HAL_OK) {
    m_buck_stat[buck] = stat;
  }

	return i2c_write_result;
}

e_buck_stat_t pmic_buck_stat(e_pmic_buck_t buck_id) {
  return m_buck_stat[buck_id];
}