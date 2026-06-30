/* 
CHARGER TI BQ25792 
Data sheet : https://www.ti.com/lit/ds/symlink/bq25672.pdf?ts=1701049330209&ref_url=https%253A%252F%252Fwww.ti.com%252Fproduct%252FBQ25672%252Fpart-details%252FBQ25672RQMR%253Futm_source%253Dgoogle%2526utm_medium%253Dcpc%2526utm_campaign%253Docb-tistore-promo-app_opn_en-cpc-storeic-google-wwe%2526utm_content%253DDevice%2526ds_k%253DBQ25672RQMR%2526DCM%253Dyes%2526gad_source%253D1%2526gclid%253DCjwKCAiA9ourBhAVEiwA3L5RFtgBBTPKxin9a9QigmmRju6Ib1lDdjpNgRo53sYJkY9yz08eWQyKOBoCC98QAvD_BwE%2526gclsrc%253Daw.ds
*/
#include "charger_bq25792.h"
#include "aifi_inc/aifi_config.h"
#include "fsm.h"

#define CHARGER_I2C_ADDR (0x6B << 1)
#define LIMIT_CURR_REG (0x03)
#define CHRG_WDG_REG (0x10)
#define CHRG_CHRG_STAT_REG (0x1B)

typedef enum {
  k_CHRG_STAT_BIT_IINDPM_STAT = 7,  //IINDPM status (forward mode) or IOTG status (OTG mode)
  k_CHRG_STAT_BIT_VINDPM_STAT = 6,  //VINDPM status (forward mode) or VOTG status (OTG mode)
  k_CHRG_STAT_BIT_WD_STAT = 5,      //I2C watch dog timer status
  k_CHRG_STAT_BIT_NONE = 4,         //RESERVED
  k_CHRG_STAT_BIT_PG_STAT = 3,               //Power Good Status
  k_CHRG_STAT_BIT_AC2_PRESENT_STAT = 2, //VAC2 insert status
  k_CHRG_STAT_BIT_AC1_PRESENT_STAT = 1, //VAC1 insert status
  k_CHRG_STAT_BIT_VBUS_PRESENT_STAT = 0, //VBUS present status
  k_CHRG_STAT_BIT_NUM = 8
} e_chrg_stat_reg_bit;

uint8_t charg_stat_reg_flag[k_CHRG_STAT_BIT_NUM] = {0};
static e_chrg_stat_t m_chrg_stat = k_chrg_stat_unplug;

void Charger_init () {
  Charger_wdg_unlock();
  Charger_set_curr_limit_mA(CHRG_LIMIT_CURR_MA);
  // Charger_wdg_lock();
}

void Charger_set_curr_limit_mA(uint16_t curr_limit) {
    HAL_StatusTypeDef i2c_result;
    uint8_t limit_curr_H = ((curr_limit - 50) / 10 + 1) >> 8;
    uint8_t limit_curr_L = ((curr_limit - 50) / 10 + 1);
    uint8_t config_buf[3] = {0};

    
    config_buf[0] = LIMIT_CURR_REG;
    config_buf[1] = limit_curr_H;

    i2c_result = HAL_I2C_Master_Transmit(&hi2c1,
                                         CHARGER_I2C_ADDR,
                                         config_buf, 2,
                                         HAL_MAX_DELAY);
    if(i2c_result == HAL_ERROR) {
      fsm_set_error_code(k_ERROR_CHRG_SET_CURR_LIMIT);
      return;
    }

    config_buf[0] = LIMIT_CURR_REG+1;                                         
    config_buf[1] = limit_curr_L;                                         
    
    i2c_result = HAL_I2C_Master_Transmit(&hi2c1,
                                         CHARGER_I2C_ADDR,
                                         config_buf, 2,
                                         HAL_MAX_DELAY);

    if(i2c_result == HAL_ERROR) {
      fsm_set_error_code(k_ERROR_CHRG_SET_CURR_LIMIT);
      return;
    }
}

void Charger_wdg_unlock() {
    HAL_StatusTypeDef i2c_result;
    
    uint8_t config_buf[2] = {0};
    
    config_buf[0] = CHRG_WDG_REG;
    config_buf[1] = 0x0d; //unlock cmd

    i2c_result = HAL_I2C_Master_Transmit(&hi2c1,
                                         CHARGER_I2C_ADDR,
                                         config_buf, 2,
                                         HAL_MAX_DELAY);
    // HAL_Delay(100); //use HAL lib because this init be called in main()
    if(i2c_result == HAL_ERROR) {
      fsm_set_error_code(k_ERROR_CHRG_WDG_UNLOCK);
      return;
    }
}

void Charger_wdg_lock() {
    HAL_StatusTypeDef i2c_result;
    uint8_t config_buf[2] = {0};
    
    config_buf[0] = CHRG_WDG_REG;
    config_buf[1] = 0x05; //lock cmd

    i2c_result = HAL_I2C_Master_Transmit(&hi2c1,
                                         CHARGER_I2C_ADDR,
                                         config_buf, 2,
                                         HAL_MAX_DELAY);
    // HAL_Delay(100); //use HAL lib because this init be called in main()
    if(i2c_result == HAL_ERROR) {
      fsm_set_error_code(k_ERROR_CHRG_WDG_LOCK);
      return;
    }
}

static uint8_t chrg_stat_flag = 0;
void update_Charger_vbus_present_stat() {
  HAL_StatusTypeDef i2c_result;
  uint8_t query_reg = CHRG_CHRG_STAT_REG;
  uint8_t rx_data = 0;

  i2c_result = HAL_I2C_Master_Transmit(&hi2c1,
                                        CHARGER_I2C_ADDR,
                                        &query_reg, 1,
                                        HAL_MAX_DELAY);
                          
  i2c_result = HAL_I2C_Master_Receive(&hi2c1, 
                                        CHARGER_I2C_ADDR, 
                                        &rx_data, 1,
                                        HAL_MAX_DELAY);
  if(i2c_result == HAL_ERROR) {
    fsm_set_error_code(k_ERROR_CHRG_WDG_LOCK);
    return;
  }
  
  chrg_stat_flag = rx_data;
  for (uint8_t bit_idx = 0; bit_idx < k_CHRG_STAT_BIT_NUM; bit_idx++) {
    charg_stat_reg_flag[bit_idx] = ((chrg_stat_flag >> bit_idx) & 0x01);
  }
  
}

void check_charging_stat () {

  update_Charger_vbus_present_stat();

  if (charg_stat_reg_flag[k_CHRG_STAT_BIT_VBUS_PRESENT_STAT]) {
    m_chrg_stat = k_chrg_stat_pogo_chrg;
  } else {
    m_chrg_stat = k_chrg_stat_unplug;
  }
}

e_chrg_stat_t get_charging_stat () {
  return m_chrg_stat;
}