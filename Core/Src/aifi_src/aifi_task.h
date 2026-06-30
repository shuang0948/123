#ifndef __AIFI_TASK_H__
#define __AIFI_TASK_H__

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "main.h"
#include "cmsis_os.h"
#include "../Inc/lora_e32.h"
#include "../Inc/led_ws2812.h"
#include "../Inc/ir_proximity.h"
#include "../Inc/joint_servo.h"
#include "../Inc/pmic_mps2039.h"
#include "../Inc/gauge_bq34z100g1.h"
#include "../Inc/motion_engine.h"


#define LED_BREATH_MODE 0

//---------Mode-------------
extern int T_Weight;
//--------Tail Servo------------
#define  ID1       1      // MOTOR_TAIL_FIRST
#define  ID2       2      // MOTOR_TAIL_LAST 
#define N_MOTOR 2

extern int const A; //總數 total
extern int i; //index　動作索引 action index
extern int n;
extern int N;
extern uint16_t turn_intvl_time;
extern uint16_t straight_intvl_time;
extern uint16_t position_now;
extern double theta_last[2];
extern double shift;
extern double t;
extern double w_1;
extern double w_2;
extern double amppt;
extern double w; //w　之倍數 multiplier
extern const double Period[8]; //Cycle time
extern const double Turn_1[8][12];
extern const double S_1[2][20];
extern double Period_S[1];
extern const double S_h[k_head_motion_num-1][3][9];
extern const double w_speed[k_head_motion_num-1][3][4];

//---------Gravity--------------
//---------Avoidance mode------------------------------
extern bool para_reflash;
//------------random motion data base----------------------------
#define DRAMA_NUM 22
extern uint8_t drama_index;
extern const double drama[DRAMA_NUM];
//----------------------------------------------------------------------------------------------------

extern void motion_task(void *argument);
extern void sensor_task(void *argument);
extern void gravity_task(void *argument);


void RF();

#endif /*__AIFI_TASK_H__*/