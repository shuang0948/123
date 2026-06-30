#ifndef __IR_PROXIMITY_H__
#define __IR_PROXIMITY_H__
/*
https://programmerall.com/article/9554581241/
*/

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef enum {
 k_ir_none = -1,
 k_ir_right = 0,
 k_ir_bottom = 1,
 k_ir_front = 2,
 k_ir_left = 3,
 k_ir_all = 4
}e_ir_sensor_t;

typedef enum {
  k_ir_calib_idle,
  k_ir_calib_processing,
  k_ir_calib_error
}e_ir_calib_stat_t;

typedef enum {
  k_obst_stat_none,
  k_obst_stat_f,
  k_obst_stat_l,
  k_obst_stat_r,
  k_obst_stat_fl,
  k_obst_stat_fr,
  k_obst_stat_flr,
  k_obst_stat_num
} e_obst_stat;

void IR_Init();
uint16_t IR_GetIR_DATA(e_ir_sensor_t ir_dir);
void IR_GetIR_Voltage(float *vol_r, float *vol_c, float *vol_l);
void ir_thold_init();
void IR_calibration_process(e_ir_sensor_t ir_calib_dir);
void start_calib_ir(e_ir_sensor_t target_ir);
e_ir_calib_stat_t ir_get_calib_stat (void);
uint8_t get_ir_trigg_stat (e_ir_sensor_t ir_idx);
void Read_IR();
uint16_t get_IR_thold(e_ir_sensor_t ir_dir);

#ifdef __cplusplus
}
#endif
#endif /*__IR_PROXIMITY_H__ */