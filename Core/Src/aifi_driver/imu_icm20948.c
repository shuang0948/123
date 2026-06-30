#include "imu_icm20948.h"
#include "../third_party/MadgwickAHRS.h"
#include <stdint.h>
#include <math.h>

#define PI 3.14159265358979323846f  // PI
#define DEG_TO_RAD (PI / 180.0f)    // 角度轉徑度
#define RAD_TO_DEG (180.0f / PI)    // 徑度轉角度

static I2C_HandleTypeDef *_hi2c;              // I2C位置
static uint16_t _addr;                        // ICM I2C地址
enum ICM_STATE _icm_state = ICM_STATE_INITED; // ICM 初始化狀態
static ImuRaw_t _imu_raw;                     // ICM 原始讀值
static ImuData_t *_ptr_imu_data;              // ICM 資料存放位置指標
static uint32_t timer;                        // 計時器
static uint32_t dt = 0;                       // 時間變動量

// 陀螺儀偏置（X, Y, Z）
static float gyro_bias_x = 0.0f;    // X軸變動量
static float gyro_bias_y = 0.0f;    // Y軸變動量
static float gyro_bias_z = 0.0f;    // Z軸變動量

/**
 * ICM 初始化
 */
uint16_t ICM_Init(I2C_HandleTypeDef *hi2c, uint16_t addr, ImuData_t *imu_data)
{
  /*
    儲存配置資訊
  */
  _hi2c = hi2c;
  _addr = addr;
  _ptr_imu_data = imu_data;

  /*
    WIA 檢查
  */
  uint8_t who_am_i = 0;
  ICM_SelectBank(USER_BANK_0);
  ICM_readBytes(ICM_REG_WHO_AM_I, &who_am_i, 1);
  // if (who_am_i != 0xEA)
  // {
  //   _icm_state = ICM_STATE_UNINIT;
  //   return 0;
  // }

  /*
    初始化結束
  */
  _icm_state = ICM_STATE_INITED;
  return 1;
}

// uint32_t error = 0; // DEBUG用
/**
 * ICM 記憶體讀取
 */
HAL_StatusTypeDef ICM_readBytes(uint8_t reg, uint8_t *pData, uint16_t Size)
{
  if (_icm_state != ICM_STATE_INITED)
    return HAL_ERROR;
  HAL_StatusTypeDef i2c_result = HAL_ERROR;
  i2c_result = HAL_I2C_Mem_Read(_hi2c, _addr << 1, reg, I2C_MEMADD_SIZE_8BIT, pData, Size, 10);
  if (i2c_result == HAL_ERROR)
  {
    // error = HAL_I2C_GetError(_hi2c); // DEBUG用
    return i2c_result;
  }
  i2c_result = HAL_OK;
  return i2c_result;
}

/**
 * ICM 記憶體寫入
 */
HAL_StatusTypeDef ICM_writeBytes(uint8_t reg, uint8_t *pData, uint16_t Size)
{
  if (_icm_state != ICM_STATE_INITED)
    return HAL_ERROR;
  HAL_StatusTypeDef i2c_result = HAL_ERROR;
  i2c_result = HAL_I2C_Mem_Write(_hi2c, _addr << 1, reg, I2C_MEMADD_SIZE_8BIT, pData, Size, 10);
  if (i2c_result == HAL_ERROR)
  {
    // error = HAL_I2C_GetError(_hi2c); // DEBUG用
    return i2c_result;
  }
  i2c_result = HAL_OK;
  return i2c_result;
}

/**
 * ICM 啟動
 */
// void ICM_PowerOn()
// {
//   if (_icm_state != ICM_STATE_INITED)
//     return;
  
//   /*
//     喚醒裝置並切換到內部時鐘
//   */
//   uint8_t data = 0x01;
//   ICM_writeBytes(ICM_REG_PWR_MGMT_1, &data, 1);
  
//   /*
//     啟用加速度和陀螺儀
//   */
//   data = 0x00;
//   osDelay(10);
//   ICM_writeBytes(ICM_REG_PWR_MGMT_2, &data, 1);

//   /*
//     初始化計時器 & 第一次調用 UpData
//   */
//   timer = HAL_GetTick();
//   ICM_UpdateData();
// }
void ICM_PowerOn(void)
{
    if (_icm_state != ICM_STATE_INITED)
        return;

    uint8_t data;

    ICM_SelectBank(0);
    // Step 1: 重設所有寄存器（必要）
    data = 0x80; // DEVICE_RESET
    ICM_writeBytes(ICM_REG_PWR_MGMT_1, &data, 1);
    osDelay(100); // 等待穩定

    // Step 2: 喚醒裝置並切換到自動選擇最佳時鐘（自動使用陀螺儀時鐘）
    data = 0x01; // CLKSEL = Auto select best clock
    ICM_writeBytes(ICM_REG_PWR_MGMT_1, &data, 1);
    osDelay(10);

    // Step 3: 啟用所有感測器（加速度與陀螺儀）
    data = 0x00; // 啟用全部
    ICM_writeBytes(ICM_REG_PWR_MGMT_2, &data, 1);
    osDelay(10);

    ICM_SelectBank(2);
    // Step 4: 設定陀螺儀與加速度量測範圍與濾波器（可根據需求修改）
    uint8_t gyro_config = 0x00; // ±250 dps
    uint8_t accel_config = 0x00; // ±2g
    ICM_writeBytes(0x01, &gyro_config, 1);
    ICM_writeBytes(0x14, &accel_config, 1);
    ICM_SelectBank(0);
    osDelay(10);
    // Step 5: 初始化計時器 & 第一次讀取
    timer = HAL_GetTick();
    ICM_UpdateData();
}

/**
 * ICM Bank切換
 */
void ICM_SelectBank(uint8_t bank)
{
  ICM_writeBytes(ICM_REG_BANK_SEL, &bank, 1);
}

/**
 * 校準陀螺儀偏置（靜止時執行，所有軸）
 */
void ICM_CalibrateGyroBias_Stats(int samples)
{
  uint8_t data[6];

  /*
    拋棄前50筆資料
  */
  const int discard = 50;
  for (int i = 0; i < discard; i++)
  {
    ICM_readBytes(ICM_GYRO_XOUT_H, data, 6);
    osDelay(5);
  }

  /*
    讀取並取得校正值
    Welford 算法
  */
  float mean_x = 0, mean_y = 0, mean_z = 0;   // 平均值
  int count = 0;                              // 計數

  for (int i = 0; i < samples; i++)
  {
    ICM_readBytes(ICM_GYRO_XOUT_H, data, 6);
    float gx = (int16_t)((data[0] << 8) | data[1]) / 131.0f;
    float gy = (int16_t)((data[2] << 8) | data[3]) / 131.0f;
    float gz = (int16_t)((data[4] << 8) | data[5]) / 131.0f;

    count++;
    float dx = gx - mean_x;
    mean_x += dx / count;
    float dy = gy - mean_y;
    mean_y += dy / count;
    float dz = gz - mean_z;
    mean_z += dz / count;

    osDelay(10);
  }

  gyro_bias_x = mean_x;
  gyro_bias_y = mean_y;
  gyro_bias_z = mean_z;
}

/**
 * @brief ### ICM 資料更新
 *
 * 讀取並更新ICM資料
 * 
 */
void ICM_UpdateData()
{
  if (_icm_state != ICM_STATE_INITED)
    return;

  uint8_t data[12];

  /*
    原始資料讀取
  */
  ICM_SelectBank(USER_BANK_0);  // 切換到Bank0讀取加速度和陀螺儀

  ICM_readBytes(ICM_ACCEL_XOUT_H, data, 12); // 讀取加速度與陀螺儀
  _imu_raw.accel[0] = (int16_t)((data[0] << 8) | data[1]);    // 加速度X
  _imu_raw.accel[1] = (int16_t)((data[2] << 8) | data[3]);    // 加速度Y
  _imu_raw.accel[2] = (int16_t)((data[4] << 8) | data[5]);    // 加速度Z
  _imu_raw.gyro[0] = (int16_t)((data[6] << 8) | data[7]);     // 陀螺儀X
  _imu_raw.gyro[1] = (int16_t)((data[8] << 8) | data[9]);     // 陀螺儀Y
  _imu_raw.gyro[2] = (int16_t)((data[10] << 8) | data[11]);   // 陀螺儀Z

  /*
    資料單位轉換
  */
  // 量程: ±2g，單位: g (預設)
  _ptr_imu_data->accel_x = _imu_raw.accel[0] / 16384.0f;
  _ptr_imu_data->accel_y = _imu_raw.accel[1] / 16384.0f;
  _ptr_imu_data->accel_z = _imu_raw.accel[2] / 16384.0f;
  // 量程: ±250 °/s，單位: °/s (預設)
  _ptr_imu_data->gyro_x = (_imu_raw.gyro[0] / 131.0f) - gyro_bias_x;
  _ptr_imu_data->gyro_y = (_imu_raw.gyro[1] / 131.0f) - gyro_bias_y;
  _ptr_imu_data->gyro_z = (_imu_raw.gyro[2] / 131.0f) - gyro_bias_z;

  /*
    時間計算
  */
  dt = HAL_GetTick() - timer;   // 時間變動量
  timer = HAL_GetTick();        // 計時器更新
  sampleFreq = 1000.0f / dt;    // 當前頻率(變量定義於第三方庫中)

  /*
  板子IMU方向與Madgwick算法定義不同，需調整軸向
  */
  _ptr_imu_data->gyro_z = -_ptr_imu_data->gyro_z;
  _ptr_imu_data->accel_z = -_ptr_imu_data->accel_z;
  _ptr_imu_data->gyro_y = -_ptr_imu_data->gyro_y;  
  _ptr_imu_data->accel_y = -_ptr_imu_data->accel_y;
  /*
    姿態感測
  */
  // 調用四元數更新
  MadgwickAHRSupdateIMU(
      _ptr_imu_data->gyro_x * DEG_TO_RAD,
      _ptr_imu_data->gyro_y * DEG_TO_RAD,
      _ptr_imu_data->gyro_z * DEG_TO_RAD,
      _ptr_imu_data->accel_x,
      _ptr_imu_data->accel_y,
      _ptr_imu_data->accel_z);
  // 四元數轉換為旋轉量
  _ptr_imu_data->roll = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG;
  _ptr_imu_data->pitch = asinf(2.0f * (q0 * q2 - q3 * q1)) * RAD_TO_DEG;
  _ptr_imu_data->yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD_TO_DEG;
}