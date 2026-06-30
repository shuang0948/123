#ifndef __PWM_SERVO_H__
#define __PWM_SERVO_H__

#include "stdint.h"
#include "../../Core/Src/lib/pwm_controller_pca9685.h"

#define PWM_FREQ 196.8f
#define PWM_PERIOD_US (1.0f/PWM_FREQ*1000000.0f)
/*SAVOX*/
#define MAX_PULSE_WIDTH_US 2500.0f
#define MIN_PULSE_WIDTH_US 500.0f
#define MAX_DEG (+90.0)
#define MIN_DEG (-90.0)
#define DETACH_ON

/*FEETECH*/
// #define MAX_PULSE_WIDTH_US 2500
// #define MIN_PULSE_WIDTH_US 500
// #define MAX_DEG (+120.0)
// #define MIN_DEG (-120.0)
// #define DETACH_ON

/*OMG*/
// #define MAX_PULSE_WIDTH_US 2500.0
// #define MIN_PULSE_WIDTH_US 500.0
// #define MAX_DEG (+90.0)
// #define MIN_DEG (-90.0)
// #define DETACH_ON

#define MAX_DUTY_PERCNTAGE (MAX_PULSE_WIDTH_US/PWM_PERIOD_US)*100
#define MIN_DUTY_PERCNTAGE (MIN_PULSE_WIDTH_US/PWM_PERIOD_US)*100

//Left hand
#define TURTLE_B_ID1_LIMIT_MAX (65)
#define TURTLE_B_ID1_LIMIT_MIN (-65)
#define TURTLE_B_ID2_LIMIT_MAX (50)
#define TURTLE_B_ID2_LIMIT_MIN (-50)
#define TURTLE_B_ID3_LIMIT_MAX (0) 
#define TURTLE_B_ID3_LIMIT_MIN (-65)
//Right hand
#define TURTLE_B_ID4_LIMIT_MAX (65)
#define TURTLE_B_ID4_LIMIT_MIN (-65)
#define TURTLE_B_ID5_LIMIT_MAX (50)
#define TURTLE_B_ID5_LIMIT_MIN (-50)
#define TURTLE_B_ID6_LIMIT_MAX (65)
#define TURTLE_B_ID6_LIMIT_MIN (0)
//Head
#define TURTLE_B_ID7_LIMIT_MAX (30)
#define TURTLE_B_ID7_LIMIT_MIN (-20)

typedef enum {
  k_turtle_b_servo_id1_max,
  k_turtle_b_servo_id1_min,
  k_turtle_b_servo_id2_max,
  k_turtle_b_servo_id2_min,
  k_turtle_b_servo_id3_max,
  k_turtle_b_servo_id3_min,
  k_turtle_b_servo_id4_max,
  k_turtle_b_servo_id4_min,
  k_turtle_b_servo_id5_max,
  k_turtle_b_servo_id5_min,
  k_turtle_b_servo_id6_max,
  k_turtle_b_servo_id6_min,
  k_turtle_b_servo_id7_max,
  k_turtle_b_servo_id7_min,
  k_turtle_b_servo_num
} turtle_b_servo;
//---------------DUCK---------------------
#define DUCK_ID1_OFFSET 0
#define DUCK_ID2_OFFSET 0
#define DUCK_ID3_OFFSET 0
#define DUCK_ID4_OFFSET 0
#define DUCK_ID5_OFFSET 0
#define DUCK_ID6_OFFSET 0
#define DUCK_ID7_OFFSET 0
#define DUCK_ID8_OFFSET 0

#define DUCK_INIT_ANGLE_ID1 (0)
#define DUCK_INIT_ANGLE_ID2 (0)
#define DUCK_INIT_ANGLE_ID3 (DUCK_ID3_OFFSET)
#define DUCK_INIT_ANGLE_ID4 (0)
#define DUCK_INIT_ANGLE_ID5 (0)
#define DUCK_INIT_ANGLE_ID6 (0)
#define DUCK_INIT_ANGLE_ID7 (0)
#define DUCK_INIT_ANGLE_ID8 (0)
//left leg
#define DUCK_ID1_LIMIT_MAX (40)
#define DUCK_ID1_LIMIT_MIN (-10)
//right leg
#define DUCK_ID2_LIMIT_MAX (10)
#define DUCK_ID2_LIMIT_MIN (-40)

/*-----------------------------*/
//TODO: update all servo angle limit.

//Neck Yaw
#define DUCK_ID3_LIMIT_MAX (10+DUCK_ID3_OFFSET) 
#define DUCK_ID3_LIMIT_MIN (-10+DUCK_ID3_OFFSET)

//Neck Bone
#define DUCK_ID4_LIMIT_MAX (35)  //U 
#define DUCK_ID4_LIMIT_MIN (-20) //D

#define DUCK_ID5_LIMIT_MAX (60)  //D
#define DUCK_ID5_LIMIT_MIN (-10) //U

#define DUCK_ID6_LIMIT_MAX (90)  //U
#define DUCK_ID6_LIMIT_MIN (-50) //D

#define DUCK_ID7_LIMIT_MAX (-60) // Stuck
#define DUCK_ID7_LIMIT_MIN (-120) // Stuck
//Tail
#define DUCK_ID8_LIMIT_MAX (35) 
#define DUCK_ID8_LIMIT_MIN (-5)
/*------------------------------*/
typedef enum {
  k_duck_servo_id1,
  k_duck_servo_id2,
  k_duck_servo_id3,
  k_duck_servo_id4,
  k_duck_servo_id5,
  k_duck_servo_id6,
  k_duck_servo_id7,
  k_duck_servo_id8,
  k_duck_servo_num
} e_duck_servo;

typedef enum {
  k_duck_servo_id1_max,
  k_duck_servo_id2_max,
  k_duck_servo_id3_max,
  k_duck_servo_id4_max,
  k_duck_servo_id5_max,
  k_duck_servo_id6_max,
  k_duck_servo_id7_max,
  k_duck_servo_id8_max,
  k_duck_servo_id1_min,
  k_duck_servo_id2_min,
  k_duck_servo_id3_min,
  k_duck_servo_id4_min,
  k_duck_servo_id5_min,
  k_duck_servo_id6_min,
  k_duck_servo_id7_min,
  k_duck_servo_id8_min, 
  k_duck_servo_double_num
} e_duck_servo_limit;

/*FISH V2*/
#define FISH_ID1_COMPENSATION 0
#define FISH_ID2_COMPENSATION 0

#define FISH_V2_ID1_LIMIT_MAX (35+FISH_ID1_COMPENSATION)
#define FISH_V2_ID1_LIMIT_MIN (-35+FISH_ID1_COMPENSATION)

#define FISH_V2_ID2_LIMIT_MAX (60+FISH_ID2_COMPENSATION)
#define FISH_V2_ID2_LIMIT_MIN (-60+FISH_ID2_COMPENSATION)

typedef enum {
  k_fish_v2_servo_id1_max,
  k_fish_v2_servo_id1_min,
  k_fish_v2_servo_id2_max,
  k_fish_v2_servo_id2_min,
  k_fish_v2_servo_id3_max,
  k_fish_v2_servo_id3_min,
  k_fish_v2_servo_num
} fish_v2_servo;

void pwm_servo_move_to_deg(uint8_t id,int8_t deg);
void pwm_servo_move_to_deg_batch(serve_id_deg_t servo_list[], int list_size);
void pwm_servo_init(uint8_t pca_id,pca9685_handle_t* p_handle);


typedef enum {
  k_gravity_cmd_done = 0,
  k_gravity_cmd_floating = 1,
  k_gravity_cmd_diving = 2,
  k_gravity_cmd_balance = 3,
  k_gravity_cmd_calib = 4,
  k_gravity_cmd_num = 5
} e_gravity_cmd_t;

typedef enum {
  k_turble_cmd_front,
  k_turble_cmd_back,
  k_turble_cmd_stop,
  k_turble_cmd_done,
  k_turble_cmd_num
} e_turble_cmd_t;

typedef enum {
  k_grav_sen_both_toggle,
  k_grav_sen_f_toggle,
  k_grav_sen_b_toggle,
  k_grav_sen_no_toggle
} e_gravity_sensor_stat_t;

void GM_Init(TIM_HandleTypeDef *htim);
void insert_gravity_cmd(e_gravity_cmd_t cmd);
GPIO_PinState limit_sw_front_toggled();
uint32_t gm_get_move_times();
e_gravity_cmd_t get_gm_cmd();
#endif /* __PWM_SERVO_H__ */