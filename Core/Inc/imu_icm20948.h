#ifndef _IMU_ICM20948_H__
#define _IMU_ICM20948_H__
#ifdef __cplusplus
extern "C"
{
#endif
#include "main.h"

#define ICM_REG_WHO_AM_I 0x00
#define ICM_REG_BANK_SEL 0x7F
#define ICM_REG_PWR_MGMT_1 0x06
#define ICM_REG_PWR_MGMT_2 0x07
#define ICM_ACCEL_XOUT_H 0X2D
#define ICM_ACCEL_XOUT_L 0x2E
#define ICM_ACCEL_YOUT_H 0X2F
#define ICM_ACCEL_YOUT_L 0x30
#define ICM_ACCEL_ZOUT_H 0X31
#define ICM_ACCEL_ZOUT_L 0x32
#define ICM_GYRO_XOUT_H 0x33
#define ICM_GYRO_XOUT_L 0x34
#define ICM_GYRO_YOUT_H 0x35
#define ICM_GYRO_YOUT_L 0x36
#define ICM_GYRO_ZOUT_H 0x37
#define ICM_GYRO_ZOUT_L 0x38
#define ICM_MAG_XOUT_L 0x03
#define ICM_MAG_XOUT_H 0x04
#define ICM_MAG_YOUT_L 0x05
#define ICM_MAG_YOUT_H 0x06
#define ICM_MAG_ZOUT_L 0x07
#define ICM_MAG_ZOUT_H 0x08

#define USER_BANK_0 0x00
#define USER_BANK_1 0x10
#define USER_BANK_2 0x20
#define USER_BANK_3 0x30

  enum ICM_STATE
  {
    ICM_STATE_UNINIT,
    ICM_STATE_INITED,
    ICM_STATE_ERROR_READ,
    ICM_STATE_ERROR_WRITE
  };

  typedef struct
  {
    int16_t accel[3];
    int16_t gyro[3];
    int16_t mag[3];
  } ImuRaw_t;

  typedef struct
  {
    float accel_x;
    float accel_y;
    float accel_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float mag_x;
    float mag_y;
    float mag_z;
    float yaw;
    float roll;
    float pitch;
  } ImuData_t;

  uint16_t ICM_Init(I2C_HandleTypeDef *hi2c, uint16_t addr, ImuData_t *imu_data);
  HAL_StatusTypeDef ICM_readBytes(uint8_t reg, uint8_t *pData, uint16_t Size);
  HAL_StatusTypeDef ICM_writeBytes(uint8_t reg, uint8_t *pData, uint16_t Size);
  void ICM_PowerOn();
  void ICM_SelectBank(uint8_t bank);
  void ICM_CalibrateGyroBias_Stats(int samples);
  void ICM_UpdateData();

  extern ImuData_t _imu_data;
#ifdef __cplusplus
}
#endif
#endif /* _IMU_ICM20948_H__ */