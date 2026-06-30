#include "gauge_bq34z100g1.h"
#include "fsm.h"

uint8_t gauge_cmd;

void Gauge_updateSOC(uint8_t* gauge_soc) {
    HAL_StatusTypeDef i2c_write_result;
    gauge_cmd = SOC;
    i2c_write_result = HAL_I2C_Master_Transmit(&hi2c1, 
                                               GAUGE_ADDRESS, 
                                               &gauge_cmd, 1,
		                                       HAL_MAX_DELAY);
    if(i2c_write_result == HAL_ERROR) {
      *gauge_soc = 20; //lie battery capacity if gague read error
      fsm_set_error_code(k_ERROR_GAGUE_READ_BAT_CAP_TX);
      return;
    }
    i2c_write_result = HAL_I2C_Master_Receive(&hi2c1, 
                                              GAUGE_ADDRESS, 
                                              gauge_soc, 1,
                                              HAL_MAX_DELAY);
    if(i2c_write_result == HAL_ERROR) {
      *gauge_soc = 20; //lie battery capacity if gague read error
      fsm_set_error_code(k_ERROR_GAGUE_READ_BAT_CAP_RX);
      return;
    }
}

void Gauge_updateVoltage_mv(uint16_t* gauge_voltage_mv) {
    HAL_StatusTypeDef i2c_result;
    uint8_t cmd[2] = {VOLTAGE};
    uint8_t data[2] = {0xFF, 0xFF};
    i2c_result = HAL_I2C_Master_Transmit(&hi2c1, 
                                               GAUGE_ADDRESS, 
                                               cmd, 1,
		                                       HAL_MAX_DELAY);
    if(i2c_result == HAL_ERROR) return;
    i2c_result = HAL_I2C_Master_Receive(&hi2c1, 
                                              GAUGE_ADDRESS, 
                                              data, 2,
                                              HAL_MAX_DELAY);
    if(i2c_result == HAL_ERROR) return;
    *gauge_voltage_mv = (data[1] << 8) + data[0];
}

void Gauge_update_Healthy_state(uint8_t* gauge_health_percentage) {
  HAL_StatusTypeDef i2c_write_result;
  gauge_cmd = k_GAGUE_HEALTH;
  i2c_write_result = HAL_I2C_Master_Transmit(&hi2c1, 
                                              GAUGE_ADDRESS, 
                                              &gauge_cmd, 1,
                                          HAL_MAX_DELAY);
  if (i2c_write_result == HAL_ERROR) return;
  i2c_write_result = HAL_I2C_Master_Receive(&hi2c1, 
                                            GAUGE_ADDRESS, 
                                            gauge_health_percentage, 1,
                                            HAL_MAX_DELAY);
  if (i2c_write_result == HAL_ERROR) return;
}

void Gauge_reset() {
    HAL_StatusTypeDef i2c_result;
    gauge_cmd = k_GAGUE_RESET;
    i2c_result = HAL_I2C_Master_Transmit(&hi2c1,
                                         GAUGE_ADDRESS,
                                         gauge_cmd, 1,
                                         HAL_MAX_DELAY);
    if (i2c_result == HAL_ERROR)
      return;
}

int8_t Gauge_updateCurrent_mA(int16_t* gauge_current_ma) {
    HAL_StatusTypeDef i2c_result;
    int32_t curr_raw = 0;
    uint8_t cmd[2] = {CURRENT};
    uint8_t data[2] = {0xFF, 0xFF};
    i2c_result = HAL_I2C_Master_Transmit(&hi2c1, 
                                               GAUGE_ADDRESS, 
                                               cmd, 1,
		                                       HAL_MAX_DELAY);
    if(i2c_result == HAL_ERROR) {
      *gauge_current_ma = -1; // lie battery current if read error
      fsm_set_error_code(k_ERROR_GAGUE_READ_BAT_CURR_TX);
      return -1;
    }
    i2c_result = HAL_I2C_Master_Receive(&hi2c1, 
                                              GAUGE_ADDRESS, 
                                              data, 2,
                                              HAL_MAX_DELAY);
    if(i2c_result == HAL_ERROR) {
      *gauge_current_ma = -1; // lie battery current if read error
      fsm_set_error_code(k_ERROR_GAGUE_READ_BAT_CURR_RX);
      return -1;
    }
    curr_raw = (int32_t)((data[1] << 8) + data[0]);

    if (curr_raw & 0x8000) { //negative
      *gauge_current_ma = (int16_t)(~curr_raw & 0xFFFF)+1; // 2's component
      *gauge_current_ma = 0 - *gauge_current_ma;
    } else { //positive
      *gauge_current_ma = (int16_t)curr_raw;
    }

}