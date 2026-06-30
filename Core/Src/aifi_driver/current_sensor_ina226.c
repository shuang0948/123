#include "current_sensor_ina226.h"
#include "i2c.h"

#define SERVO_NUM 8

//  REGISTERS
#define INA226_CONFIGURATION              0x00
#define INA226_SHUNT_VOLTAGE              0x01
#define INA226_BUS_VOLTAGE                0x02
#define INA226_POWER                      0x03
#define INA226_CURRENT                    0x04
#define INA226_CALIBRATION                0x05
#define INA226_MASK_ENABLE                0x06
#define INA226_ALERT_LIMIT                0x07
#define INA226_MANUFACTURER               0xFE
#define INA226_DIE_ID                     0xFF


//  CONFIGURATION MASKS
#define INA226_CONF_RESET_MASK            0x8000
#define INA226_CONF_AVERAGE_MASK          0x0E00
#define INA226_CONF_BUSVC_MASK            0x01C0
#define INA226_CONF_SHUNTVC_MASK          0x0038
#define INA226_CONF_MODE_MASK             0x0007

float _Current_LSB = 0.0;
uint32_t calib = 0;
float _shunt = 0.0;
float _maxCurrent = 0.0;

uint16_t ina_current[SERVO_NUM] = {0};
uint8_t ina_addr_list[SERVO_NUM] = {
  [0] = (0x40 << 1),
  [1] = (0x41 << 1),
  [2] = (0x42 << 1),
  [3] = (0x43 << 1),
  [4] = (0x44 << 1),
  [5] = (0x45 << 1),
  [6] = (0x46 << 1),
  [7] = (0x47 << 1)
};

int8_t INA_init_success = -1;

void ina226_init(float I_max, float R_shunt,uint8_t servo_num) {

  float shuntVoltage = I_max * R_shunt;
  if (shuntVoltage > 0.080)         return INA226_ERR_SHUNTVOLTAGE_HIGH;
  if (I_max < 0.001)           return INA226_ERR_MAXCURRENT_LOW;
  if (R_shunt < INA226_MINIMAL_SHUNT) return INA226_ERR_SHUNT_LOW;

  _Current_LSB = I_max / 32768;

  if (7.8125e-8 / R_shunt > _Current_LSB) {
    // shunt resistor determines currentLSB -> take this a starting point for currentLSB
    _Current_LSB = 7.8125e-8 / R_shunt;
  }
  //  normalize _Current_LSB to a value of 1, 2 or 5 * 1e-6 to 1e-3
  //  convert float to int
  uint16_t currentLSB_uA = (uint16_t) (_Current_LSB * 1e+6);
  currentLSB_uA++;  //  ceil() would be more precise, but uses 176 bytes of flash.

  uint16_t factor = 1;  //  1uA to 1000uA
  uint8_t i = 0;        //  1 byte loop reduces footprint
  uint8_t result = 0;
  do {
    if ( 1 * factor >= currentLSB_uA) {
      _Current_LSB = 1 * factor * 1e-6;
      result = 1;
    } else if ( 2 * factor >= currentLSB_uA) {
      _Current_LSB = 2 * factor * 1e-6;
      result = 1;
    } else if ( 5 * factor >= currentLSB_uA) {
      _Current_LSB = 5 * factor * 1e-6;
      result = 1;
    } else {
      factor *= 10;
      i++;
    }
  } while( (i < 4) && (!result) );  //  factor < 10000 

  if (result == 0) {  //  not succeeded to normalize.
    _Current_LSB = 0;
    return INA226_ERR_NORMALIZE_FAILED;
  }

  calib = round(0.00512/(_Current_LSB*R_shunt));

  while(calib > 65535) {
    _Current_LSB *= 2;
    calib >>= 1;
  }

  uint8_t data[3] = {0xFF, 0xFF};

  data[0] = INA226_CALIBRATION;
  data[1] = calib >> 8;
  data[2] = calib & 0xFF;

  for (uint8_t x = 0; x < servo_num; x++) {
    HAL_I2C_Master_Transmit(&hi2c2,
                          ina_addr_list[x],
                          &data, 3,
                          5);
    osDelay(5);
  }
  
  _maxCurrent = _Current_LSB * 32768;
  _shunt = R_shunt;
  INA_init_success = 1;
  return INA226_ERR_NONE;
}

HAL_StatusTypeDef i2c_result;
uint16_t ina226_get_Current_mA(uint8_t servo_id) {

  if (INA_init_success < 0) return;
  uint8_t cmd = INA226_CURRENT;
  uint8_t data[2] = {0xFF, 0xFF};

  i2c_result = HAL_I2C_Master_Transmit(&hi2c2,
                                       ina_addr_list[servo_id-1],
                                       &cmd, 1,
                                       5);
  if (i2c_result != HAL_OK) {
    return 0;
  }

  i2c_result = HAL_I2C_Master_Receive(&hi2c2,
                                      ina_addr_list[servo_id-1],
                                      data, 2,
                                      5);
  if (i2c_result != HAL_OK || data[0] == 0xFF) {
    return 0;
  }

  ina_current[servo_id-1] = (data[0] << 8) | data[1];

  uint16_t rslt = (uint16_t)((float)ina_current[servo_id-1] * _Current_LSB * 1000);
  return rslt;
}