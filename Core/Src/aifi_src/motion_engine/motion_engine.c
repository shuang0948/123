/*
brief: 
1. tail motion control, include remote and auto swim mode.
*/

#include "../../aifi_src/aifi_task.h"
#include "../Inc/motion_engine.h"
#include "../Inc/aifi_inc/aifi_config.h"
#include "../Inc/aifi_inc/qc_test.h"
#include "fsm.h"
#include "led_ws2812.h"
#include "../Src/lib/FLASH_PAGE_F1.h"
#include "pwm_servo.h"
#include <math.h>
#include "safety.h"
#include "FreeRTOS.h"
#include "task.h"
#include "../Inc/joint_servo.h"
#define MOTION_TASK_PERIOD_MS (20)
#define ENGINE

e_motion_amp_t sp_motion_amp = 0;

//批次傳輸i2c
void pwm_servo_move_to_deg_set(int motor_id, int motor_deg, bool continue_flag){
  // continue_flag == true表示繼續存資料、 continue_flag==false 表示這筆資料存完開始傳輸i2c
  static serve_id_deg_t batch_list[8];
  static unsigned count = 0;
  if (count >= 8) return; // 指令緩衝區已滿
  //存馬達編號和角度
  batch_list[count].id = motor_id;
  batch_list[count].deg = motor_deg;
  count++;

  if (continue_flag == false) {
        int batch_count = count;
        count = 0;
        pwm_servo_move_to_deg_batch(batch_list,batch_count);
    }

  return;
}
e_motion_amp_t avoid_motion_amp = k_amp_big;
void change_avoid_motion_amp (e_motion_amp_t amp) {

  if (amp == k_amp_big) {
    avoid_motion_amp = k_amp_big;
  } else {
    avoid_motion_amp = k_amp_small;
  }
  
}

e_motion_mode_t m_motion_mode = k_motion_normal_mode;
static e_motion_amp_t m_motion_amp = k_amp_big; //k_amp_middle改成k_amp_big
uint8_t m_js_test_en = 0;
uint8_t m_avoid_motion_done = 1;
uint8_t m_foot_motion_done = 1;

uint8_t m_head_motion_done = 1;

uint8_t get_avoid_motion_done () {
  return m_avoid_motion_done;
}

void set_foot_motion_done (uint8_t motion_done) {
  m_foot_motion_done = motion_done;
}

uint8_t get_foot_motion_done () {
  return m_foot_motion_done;
}

void set_avoid_motion_done (uint8_t motion_done) {
  m_avoid_motion_done = motion_done;
}

uint8_t get_head_motion_done () {
  return m_head_motion_done;
}

void set_head_motion_done (uint8_t motion_done) {
  m_head_motion_done = motion_done;
}

void set_motion_mode_to_eeprome(e_motion_mode_t tar_mode) {
  
  m_motion_mode = tar_mode;

  uint32_t eeprom_set_data = (uint32_t) m_motion_mode;
  eeprom_write_data(&eeprom_set_data,k_eeprom_id_motion_mode);

  switch (m_motion_mode) {
  case k_motion_active_mode:
    Motion_para = &motion_para_active[0][0];
    LED_change_basic_color(k_led_purple);
    break;
  case k_motion_normal_mode:
    Motion_para = &motion_para_normal[0][0];
    LED_change_basic_color(k_led_blue);
    break;
  case k_motion_rest_mode:
    Motion_para = &motion_para_rest[0][0];
    LED_change_basic_color(k_led_light_blue);
    break;
  }
  led_cmd_update();
  turn_intvl_time = MOTION_TURN_INTERVAL_MS[m_motion_mode];
  straight_intvl_time = MOTION_STRAIGHT_INTERVAL_MS[m_motion_mode];
}

void set_motion_mode(e_motion_mode_t tar_mode) {
  
  m_motion_mode = tar_mode;

  switch (m_motion_mode) {
  case k_motion_active_mode:
    Motion_para = &motion_para_active[0][0];
    LED_change_basic_color(k_led_purple);
    m_motion_amp = k_amp_big;
    break;
  case k_motion_normal_mode:
    Motion_para = &motion_para_normal[0][0];
    LED_change_basic_color(k_led_blue);
    m_motion_amp = k_amp_middle;
    break;
  case k_motion_rest_mode:
    Motion_para = &motion_para_rest[0][0];
    LED_change_basic_color(k_led_light_blue);
    m_motion_amp = k_amp_small;
    break;
  }
  led_cmd_update();

  turn_intvl_time = MOTION_TURN_INTERVAL_MS[m_motion_mode];
  straight_intvl_time = MOTION_STRAIGHT_INTERVAL_MS[m_motion_mode];
}

e_motion_mode_t get_motion_mode () {
  return m_motion_mode;
}

void enable_js_factory_test (uint8_t en) {
  m_js_test_en = en;
}

e_foot_motion_t m_motion = k_motion_none;
void change_foot_motion(e_foot_motion_t motion) {
  m_motion = motion;
}

static e_head_motion_t head_motion;
void change_head_motion(e_head_motion_t motion) {
  head_motion = motion;
}

void JS_factory_test_motion () {
  pwm_servo_move_to_deg(ID1, FISH_V2_ID1_LIMIT_MAX);
  pwm_servo_move_to_deg(ID2, FISH_V2_ID2_LIMIT_MAX);
  osDelay(1500);
  pwm_servo_move_to_deg(ID1, FISH_V2_ID1_LIMIT_MIN);
  pwm_servo_move_to_deg(ID2, FISH_V2_ID2_LIMIT_MIN);
  osDelay(1500);
}

/* Forward declarations */
void test_mouth_quack(int8_t Specify_Or_Random, uint8_t Once_mode);

//----------Tail control-----------------
static uint16_t m_tail_intvl_cnt = 0;
static uint8_t m_tail_intvl_flag = 0;

uint8_t tail_motion_ctrl(uint16_t intvl_ms) {
  /*TODO: implement tail motion control.*/
  uint8_t motion_finish = 0;
  uint8_t amp = k_amp_big;

  if (m_tail_intvl_flag) {
    if (++m_tail_intvl_cnt > intvl_ms/MOTION_TASK_PERIOD_MS) {
      m_tail_intvl_cnt = 0;
      m_tail_intvl_flag = 0;
    }
    return;
  }
  
  tail_para[amp].n %= (tail_para[amp].N + 1); //n/(N+1)　餘數 remaining number
  
  tail_para[amp].N = 1.4 / tail_para[amp].w * 100; //cycle time
  double w_speed = S_1[1][9]*tail_para[amp].w;
  double time = (double)tail_para[amp].n * MOTION_TASK_PERIOD_MS/1000; //time for fomula

  double theta_now;
  uint16_t speed;
  
  theta_now = S_1[1][0] + S_1[1][1] * cos(time * w_speed) + S_1[1][2] * sin(time * w_speed) + S_1[1][3] * cos(2 * time * w_speed) + S_1[1][4] * sin(2 * time * w_speed) + S_1[1][5] * cos(3 * time * w_speed) + S_1[1][6] * sin(3 * time * w_speed) + S_1[1][7] * cos(4 * time * w_speed) + S_1[1][8] * sin(4 * time * w_speed);
  theta_now = tail_para[amp].Amppt * (theta_now);

  if (theta_now > servo_deg_limit[k_duck_servo_id8_max]) theta_now = servo_deg_limit[k_duck_servo_id8_max];
  else if (theta_now < servo_deg_limit[k_duck_servo_id8_min]) theta_now = servo_deg_limit[k_duck_servo_id8_min];
  
  pwm_servo_move_to_deg(8,(int8_t) theta_now+servo_init_position[k_duck_servo_id8]);
  ++tail_para[amp].n;

  if (tail_para[amp].n == tail_para[amp].N + 1) {
    pwm_servo_move_to_deg(8, (servo_deg_limit[k_duck_servo_id8_min] + (int8_t) servo_deg_limit[k_duck_servo_id8_max])/2);
    m_tail_intvl_flag = 1;
    motion_finish = 1;
  }
  return motion_finish;
}

//----------foot control -----------------

static MotionController_t g_motion_controller;
void motion_task(void *argument) {
  for (;;) {
#if (QC_TEST_JOINTERVO == 1)
    // qc_test_joint_servo();
      // Set_rotate_counter_clock(2);
      // pwm_servo_move_to_deg(4, -80); 
      // pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_max] * 0.9);
      // osDelay(1000);
      // pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_max] * 0.6);
      // osDelay(1000);
      // pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_max] * 0.4);
      // osDelay(1000);
      pwm_servo_move_to_deg(8, servo_deg_limit[k_duck_servo_id8_max] * 0.1);
      osDelay(1000);
      pwm_servo_move_to_deg(8, servo_deg_limit[k_duck_servo_id8_max] * 0.4);
      osDelay(1000);
      // pwm_servo_move_to_deg(8, servo_deg_limit[k_duck_servo_id8_max] * 0.6);
      // osDelay(1000);
      // pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_min] * 0.6);
      // osDelay(1000);
      // pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_min] * 0.8);
      // osDelay(1000);

      // Set_ID(2, 1);

      // Set_motor_baud_rate(1,4);
      // Set_motor_baud_rate(2,4);
      // Set_2048_Pos(1);  
      // osDelay(500);
      // Set_2048_Pos(2);

#else
    if (fsm_get_opmode() == k_OP_FACTORY_TEST_MODE && m_js_test_en) {
      JS_factory_test_motion();
      continue;
    } else if (fsm_get_opmode() == k_OP_IDLE_MODE) {
      osDelay(MOTION_TASK_PERIOD_MS);
      continue;
    }

    if (fsm_get_opmode() == k_OP_CALIBRATION_MODE) {
      DF_Send(0x0C, 0);
      osDelay(50);
      DF_Send(0x06, 30); 
      osDelay(50);
      servo_calib_process(7); 
      servo_calib_process(8); 
      JS_Move_Speed_to_Pos(1, 2048, 500);
      osDelay(500);
      JS_Move_Speed_to_Pos(2, 2048, 500);
      osDelay(500);     

      pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_min] * 0.1);                              
      pwm_servo_move_to_deg(8, servo_deg_limit[k_duck_servo_id8_max] * 0.8);    
      servo_calib_process(1);
      servo_calib_process(2);
      servo_calib_process(3);
      servo_calib_process(4);
      // servo_calib_process(5);
      servo_calib_process(6);


      fsm_set_opmode(k_OP_IDLE_MODE);
    }
    else {
      if (fsm_get_opmode() != k_OP_AUTO_MODE) {
          for (uint8_t id = 0; id < 7; id++) {
            pwm_servo_detach(id+1);
            osDelay(100);
          } 
        
      }
      else if (fsm_get_opmode() == k_OP_AUTO_MODE) {
        // m_motion = k_motion_motionless;
        switch(m_motion) {
          case k_motion_turn_left:
            turnleft_sine(&g_motion_controller);
            break;
          case k_motion_turn_right:
            turnright_sine(&g_motion_controller);
            break;
          case k_motion_go_straight:
            go_straight_sine(&g_motion_controller,3,0); 
            break;
          case k_motion_float:
            // floating(&g_motion_controller,3); 
            go_straight_sine(&g_motion_controller,10,1);
            break;
          case k_motion_avoid_left:
            turn_left(&g_motion_controller);
            break;
          case k_motion_avoid_right:
            turn_right(&g_motion_controller);
            break;
          case k_motion_stop:
            stop(&g_motion_controller,5);
            break;
          case k_motion_motionless:
            idle_N_ms(&g_motion_controller,500);
            break;
        }   
      }
    }
    osDelay(MOTION_TASK_PERIOD_MS);
#endif
  }
}

//----------Head control-----------------

void head_motion_init() {
  // pwm_servo_move_to_deg(1, servo_deg_limit[k_duck_servo_id1_max] * 0.7);
  // pwm_servo_move_to_deg(2, servo_deg_limit[k_duck_servo_id2_max] * 0.9);
  // pwm_servo_move_to_deg(5,(int8_t) servo_deg_limit[k_duck_servo_id5_min] * 0.6);
  pwm_servo_move_to_deg(1, (int8_t)servo_init_position[k_duck_servo_id1]);
  pwm_servo_move_to_deg(2, (int8_t)servo_init_position[k_duck_servo_id2]);
  pwm_servo_move_to_deg(3, (int8_t)servo_init_position[k_duck_servo_id3]);
  pwm_servo_move_to_deg(4, (int8_t)servo_deg_limit[k_duck_servo_id4_min]*0.5);
  // pwm_servo_move_to_deg(5, (int8_t)servo_deg_limit[k_duck_servo_id5_min] * 0.6);
  pwm_servo_move_to_deg(6, (int8_t)servo_init_position[k_duck_servo_id6]);
}



uint8_t last_motion = -1;    // 記錄前一個動作
static uint32_t last_shakeup_motion_time = 0;     // 追蹤搖頭抬頭動作時間
static uint32_t last_drink_motion_time = 0;       // 追蹤喝水動作時間
static uint32_t last_drink_quick_motion_time = 0; // 追蹤快速喝水動作時間
static uint32_t last_stretch_motion_time = 0;     //伸展脖子
#define SPECIAL_MOTION_INTERVAL_MS 3000           // 3秒

uint8_t head_motion_done = 1;
uint32_t last_head_motion_time = 0;
uint16_t head_intvl_times_ms = 8000;

void servo_group_move_like_first(const uint8_t *ids,const int16_t *start_deg,const int16_t *end_deg,
                                 uint8_t num, uint16_t delay_go_ms, uint16_t delay_back_ms, uint8_t ForBorFB) 
{
  if (ids == NULL || start_deg == NULL || end_deg == NULL || num == 0) {
    return;
  }
  if (num > 8) num = 8;

  // 以第一個 id 為基準步數
  int16_t base_start = start_deg[0];
  int16_t base_end = end_deg[0];
  int16_t base_delta = base_end - base_start;
  int16_t step_dir = (base_delta > 0) ? 1 : (base_delta < 0 ? -1 : 0);
  int steps = (int)abs(base_delta);

  // 若無需移動，直接設定所有終點角度
  if (steps == 0) {
    for (uint8_t j = 0; j < num; j++) {
      pwm_servo_move_to_deg(ids[j], (int8_t)end_deg[j]);
    }
    return;
  }

  // 前進：從 start -> end，基準每次 1 度，其他依比例
  if(ForBorFB == 1 || ForBorFB == 3){
    for (int i = 1; i <= steps; i++) {
      for (uint8_t j = 0; j < num; j++) {
        int16_t total_j = end_deg[j] - start_deg[j];
        int16_t deg_j;
        if (j == 0) {
          deg_j = base_start + i * step_dir;
        } else {
          deg_j = start_deg[j] + (int)((float)total_j * i / steps);
        }
        pwm_servo_move_to_deg(ids[j], (int8_t)deg_j);
      }
      osDelay(delay_go_ms);
    }
  }

  // 返回：從 end -> start，基準每次 1 度，其他依比例
  if(ForBorFB == 2 || ForBorFB == 3){
    for (int i = 1; i <= steps; i++) {
      for (uint8_t j = 0; j < num; j++) {
        int16_t total_j = end_deg[j] - start_deg[j];
        int16_t deg_j;
        if (j == 0) {
          deg_j = base_end - i * step_dir;
        } else {
          deg_j = end_deg[j] - (int)((float)total_j * i / steps);
        }
        pwm_servo_move_to_deg(ids[j], (int8_t)deg_j);
      }
      osDelay(delay_back_ms);
    }
  }
}

// S-curve (Smoothstep) 平滑移動：
//   - 所有馬達共用同一個 smooth_t，保證同時起步、同時抵達終點
//   - 速度輪廓：緩加速 → 快速中段 → 緩減速（3t²-2t³）
//   - num_steps : 插值步數（與角度範圍解耦，建議 15~40）
//   - delay_ms  : 每步延遲 (ms)
//   - ForBorFB  : 1=去程, 2=回程, 3=來回
void servo_group_move_like_s_curve(const uint8_t *ids,
                                   const int16_t *start_deg,
                                   const int16_t *end_deg,
                                   uint8_t num,
                                   uint8_t num_steps,
                                   uint16_t delay_ms,
                                   uint8_t ForBorFB)
{
  if (ids == NULL || start_deg == NULL || end_deg == NULL || num == 0) return;
  if (num > 8)      num       = 8;
  if (num_steps == 0) num_steps = 20;  // 防呆
  if (delay_ms  == 0) delay_ms  = 5;

  // 去程：start → end，smooth_t 從 0 → 1
  if (ForBorFB == 1 || ForBorFB == 3) {
    for (uint8_t i = 1; i <= num_steps; i++) {
      float t        = (float)i / (float)num_steps;
      float smooth_t = t * t * (3.0f - 2.0f * t);  // Smoothstep: 3t²-2t³
      for (uint8_t j = 0; j < num; j++) {
        int16_t total_j = end_deg[j] - start_deg[j];
        int16_t deg_j   = start_deg[j] + (int16_t)((float)total_j * smooth_t);
        pwm_servo_move_to_deg(ids[j], (int8_t)deg_j);
      }
      osDelay(delay_ms);
    }
  }

  // 回程：end → start，smooth_t 從 0 → 1（對應角度從 end 緩緩回到 start）
  if (ForBorFB == 2 || ForBorFB == 3) {
    for (uint8_t i = 1; i <= num_steps; i++) {
      float t        = (float)i / (float)num_steps;
      float smooth_t = t * t * (3.0f - 2.0f * t);
      for (uint8_t j = 0; j < num; j++) {
        int16_t total_j = end_deg[j] - start_deg[j];
        int16_t deg_j   = end_deg[j] - (int16_t)((float)total_j * smooth_t);
        pwm_servo_move_to_deg(ids[j], (int8_t)deg_j);
      }
      osDelay(delay_ms);
    }
  }
}

//傅立葉動作統合函式
uint8_t head_motion_control(int motion){

  uint8_t amp = k_amp_big;
  double R2D = 180 / PI;
  int m = motion;
  
  // 靜態變數保存隨機選擇的 servo 6 角度，在整個動作週期中保持不變
  static int16_t rand_LRM = 0;

  tail_para[amp].n %= (tail_para[amp].N + 1); //n/(N+1)　餘數 remaining number
  tail_para[amp].N = round(2 * PI/(w_speed[m][0][0] * (MOTION_TASK_PERIOD_MS/1000.0))); //cycle time
  double time = (double)tail_para[amp].n * MOTION_TASK_PERIOD_MS/1000;

  double deg1;
  double deg2;
  double updown_deg3;
  deg1 = S_h[m][1][0] + (S_h[m][1][1] * cos(time * w_speed[m][1][0]) + S_h[m][1][2] * sin(time * w_speed[m][1][0]) + S_h[m][1][3] * cos(time * w_speed[m][1][1]) + S_h[m][1][4] * sin(time * w_speed[m][1][1]) + S_h[m][1][5] * cos(time * w_speed[m][1][2]) + S_h[m][1][6] * sin(time * w_speed[m][1][2]) + S_h[m][1][7] * cos(time * w_speed[m][1][3]) + S_h[m][1][8] * sin(time * w_speed[m][1][3]));
  deg2 = S_h[m][0][0] + (S_h[m][0][1] * cos(time * w_speed[m][0][0]) + S_h[m][0][2] * sin(time * w_speed[m][0][0]) + S_h[m][0][3] * cos(time * w_speed[m][0][1]) + S_h[m][0][4] * sin(time * w_speed[m][0][1]) + S_h[m][0][5] * cos(time * w_speed[m][0][2]) + S_h[m][0][6] * sin(time * w_speed[m][0][2]) + S_h[m][0][7] * cos(time * w_speed[m][0][3]) + S_h[m][0][8] * sin(time * w_speed[m][0][3]));
  updown_deg3 = S_h[m][2][0] + (S_h[m][2][1] * cos(time * w_speed[m][2][0]) + S_h[m][2][2] * sin(time * w_speed[m][2][0]) + S_h[m][2][3] * cos(time * w_speed[m][2][1]) + S_h[m][2][4] * sin(time * w_speed[m][2][1]) + S_h[m][2][5] * cos(time * w_speed[m][2][2]) + S_h[m][2][6] * sin(time * w_speed[m][2][2]) + S_h[m][2][7] * cos(time * w_speed[m][2][3]) + S_h[m][2][8] * sin(time * w_speed[m][2][3]));
  
  //轉換model公式
  deg1 = -2.3382 * deg1 + 148.3224;  //下三
  deg2 = -1.4138 * deg2 + 121.2413;  //上三
  updown_deg3 =  1.6658 * updown_deg3 + -108.9577;   //升降
  if (deg1 > servo_deg_limit[k_duck_servo_id1_max]) deg1 = servo_deg_limit[k_duck_servo_id1_max];
  else if (deg1< servo_deg_limit[k_duck_servo_id1_min]) deg1 = servo_deg_limit[k_duck_servo_id1_min];

  if (deg2 > servo_deg_limit[k_duck_servo_id2_max]) deg2 = servo_deg_limit[k_duck_servo_id2_max];
  else if (deg2< servo_deg_limit[k_duck_servo_id2_min]) deg2 = servo_deg_limit[k_duck_servo_id2_min];

  if (updown_deg3 > servo_deg_limit[k_duck_servo_id5_max]) updown_deg3 = servo_deg_limit[k_duck_servo_id5_max];
  else if (updown_deg3 < servo_deg_limit[k_duck_servo_id5_min]) updown_deg3 = servo_deg_limit[k_duck_servo_id5_min];

  //開始時先緩慢移動到動作起始點，用於消除抖動
  if (tail_para[amp].n == 0) {
    uint8_t ids[]   = {1, 2, 5};
    int16_t start[]   = { (int16_t)(servo_deg_limit[k_duck_servo_id1_max] * 1), 
                          (int16_t)(servo_deg_limit[k_duck_servo_id2_max] * 1),
                          (int16_t)(servo_deg_limit[k_duck_servo_id5_min] * 0.85f)};
    int16_t end[] = { (int16_t)deg1, (int16_t)deg2, (int16_t)updown_deg3};
    servo_group_move_like_first(ids, start, end, 3, 5, 5, 1);
  }

  pwm_servo_move_to_deg(1,(int8_t) deg1);
  pwm_servo_move_to_deg(2,(int8_t) deg2);
  pwm_servo_move_to_deg(5,(int8_t) updown_deg3);
  osDelay(3);
  tail_para[amp].n += 1;

  //結束時緩慢移動到指定角度
  if (tail_para[amp].n >= tail_para[amp].N + 1) {
    uint8_t ids2[]   = {1, 2, 5};
    int16_t start2[] = { (int16_t)deg1, (int16_t)deg2, (int16_t)updown_deg3};
    int16_t end2[]   = { (int16_t)(servo_deg_limit[k_duck_servo_id1_max] * 1), 
                         (int16_t)(servo_deg_limit[k_duck_servo_id2_max] * 1),
                         (int16_t)(servo_deg_limit[k_duck_servo_id5_min] * 0.85f)};
    servo_group_move_like_first(ids2, start2, end2, 3, 5, 20, 1);
    set_head_motion_done(1);//動作完成
    return;
  }
}

//小動作描述: 基底左右看
uint8_t head_motion_LRlook_head() {
  static uint8_t  m_stp_cnt     = 0;
  static uint8_t  m_total_steps = 0;
  static int16_t  m_last_deg    = 0;  // 記住上次停留角度

  if (m_stp_cnt == 0) {
    // 隨機決定本次要掃幾個定點（2~5次，加權偏小）
    uint8_t r = rand() % 10;
    if      (r < 4) m_total_steps = 2;  // 40% 掃2點
    else if (r < 7) m_total_steps = 3;  // 30% 掃3點
    else if (r < 9) m_total_steps = 4;  // 20% 掃4點
    else            m_total_steps = 5;  // 10% 掃5點
    
    m_last_deg = servo_init_position[k_duck_servo_id3]; // 從目前位置出發
  }

  //隨機選一個注視點
  int16_t id3_min = servo_deg_limit[k_duck_servo_id3_min];
  int16_t id3_max = servo_deg_limit[k_duck_servo_id3_max];
  int16_t span    = id3_max - id3_min;

  //待機範圍設定
  int16_t soft_min  = id3_min + (int16_t)(span * 0.3f);
  int16_t soft_max  = id3_max - (int16_t)(span * 0.3f);
  int16_t soft_span = soft_max - soft_min;
  int16_t max_drift = (int16_t)(soft_span * 0.5f);

  //從上次位置漂移
  int16_t delta      = (int16_t)((int32_t)(rand() % (2 * max_drift + 1)) - max_drift);
  int16_t target_deg = m_last_deg + delta;
  if (target_deg < soft_min) target_deg = soft_min;
  if (target_deg > soft_max) target_deg = soft_max;

  // 移動速度：依距離動態決定 S-curve 步數與每步延遲
  //   短距 (< 8°)  : 15步 × 8ms  ≈ 120ms  細膩緩動
  //   中距 (< 18°) : 20步 × 10ms ≈ 200ms  自然轉頭
  //   長距 (≥ 18°) : 30步 × 10ms ≈ 300ms  大幅掃視
  int16_t  dist     = abs(target_deg - m_last_deg);
  uint8_t  num_steps;
  uint16_t step_ms;
  if      (dist < 8)  { num_steps = 15; step_ms = 8;  }
  else if (dist < 18) { num_steps = 20; step_ms = 10; }
  else                { num_steps = 30; step_ms = 10; }

  uint8_t  ids[]   = {3};
  int16_t  start[] = {m_last_deg};
  int16_t  end[]   = {target_deg};
  servo_group_move_like_s_curve(ids, start, end, 1, num_steps, step_ms, 1);
  m_last_deg = target_deg;

  // 注視停留時間：短暫定點，使用非均勻分布（多為短停留）
  uint16_t gaze_ms;
  uint8_t  gaze_r = rand() % 10;
  if      (gaze_r < 5) gaze_ms = 200 + rand() % 300;   // 50%: 200~500ms
  else if (gaze_r < 8) gaze_ms = 500 + rand() % 700;   // 30%: 500~1200ms
  else                  gaze_ms = 1200 + rand() % 800;  // 20%: 1200~2000ms
  osDelay(gaze_ms);

  if (++m_stp_cnt >= m_total_steps) {
    m_stp_cnt = 0;
    // 不強制歸零，讓頭自然留在最後看的位置
    set_head_motion_done(1);
  }
}


//小動作描述: 甩頭（傅立葉擺頭，一個完整週期）
uint8_t head_motion_shake_head(){
  uint8_t amp = k_amp_big;
  float motion_period = 10;
  

  // 重置計數器，計算週期步數
  // N = Period_S[0] / (w * MOTION_TASK_PERIOD_MS/1000)
  shake_head_para[amp].n = 0;
  shake_head_para[amp].N = (uint8_t)round(
      Period_S[0] / (shake_head_para[amp].w * motion_period / 1000.0));

  // 使用 S_1[1]（Joint 2 係數）控制 servo 3 左右擺頭
  double w_spd = S_1[1][9] * shake_head_para[amp].w;

  int16_t deg3_min = (int16_t)servo_deg_limit[k_duck_servo_id3_min];
  int16_t deg3_max = (int16_t)servo_deg_limit[k_duck_servo_id3_max];
  int16_t init_pos = (int16_t)servo_init_position[k_duck_servo_id3];

  // 跑完整個傅立葉週期（blocking）
  for (; shake_head_para[amp].n <= shake_head_para[amp].N; shake_head_para[amp].n++) {
    double time = (double)shake_head_para[amp].n * motion_period / 1000.0;

    // 4階傅立葉展開
    double theta_now = S_1[1][0]
        + S_1[1][1] * cos(  time * w_spd) + S_1[1][2] * sin(  time * w_spd)
        + S_1[1][3] * cos(2*time * w_spd) + S_1[1][4] * sin(2*time * w_spd)
        + S_1[1][5] * cos(3*time * w_spd) + S_1[1][6] * sin(3*time * w_spd)
        + S_1[1][7] * cos(4*time * w_spd) + S_1[1][8] * sin(4*time * w_spd);

    // 振幅縮放 + 疊加初始位置
    int16_t target = (int16_t)(shake_head_para[amp].Amppt * theta_now) + init_pos;

    // Clamp：限制在 servo 3 物理範圍內
    if      (target > deg3_max) target = deg3_max;
    else if (target < deg3_min) target = deg3_min;

    pwm_servo_move_to_deg(3, (int8_t)target);
    osDelay(20);
  }

  // 歸位到初始角度
  pwm_servo_move_to_deg(3, (int8_t)init_pos);

  set_head_motion_done(1);
  return 1;
}

//小動作描述: 張開嘴巴（並隨機播放叫聲）
uint8_t head_motion_open_mouth(){
  test_mouth_quack(1, 1); // 隨機播放音檔（show_table index 0~3），一次性模式
  pwm_servo_move_to_deg(1,(int8_t) servo_deg_limit[k_duck_servo_id1_max]);
  osDelay(300);
  pwm_servo_move_to_deg(1,(int8_t) servo_deg_limit[k_duck_servo_id1_min]);
  osDelay(300);
  set_head_motion_done(1);//動作完成
  return 1;
}

//簡單小動作權重分配實現，之後會用馬可夫取代
// 改為只設置狀態，不執行動作，避免在 sensor_task 中阻塞
uint8_t little_rand_motion(){
  uint8_t num  = (uint8_t)(rand() % 100);
  if (num < 40) {
    change_head_motion(k_head_motion_little_open_mouth);
    return 0;
  } 
  else if(num < 80){
    change_head_motion(k_head_motion_little_shake);
    return 0;
  }
  else{
    change_head_motion(k_head_motion_little_LRlook);
    return 0;
  }
}

//隨機低下左右看
uint8_t head_motion_rand_look(){
  static uint8_t m_stp_cnt  = 0;
  static int16_t last_deg2  = 0;  // 記住上次 ID2 停留角度
  static int16_t last_deg6  = 0;  // 記住上次 ID6 停留角度

  float rand_amp = (rand() % 6) * 0.2f;  // 0.0 ~ 1.0 (步進 0.2)

  // 2,6 馬達隨機目標幅度與方向
  int16_t target_deg2 = (int16_t)((rand()%2 == 0)
    ?  servo_deg_limit[k_duck_servo_id2_max]
    :  servo_deg_limit[k_duck_servo_id2_min] * 0.6f) * rand_amp;
  int16_t target_deg6 = (int16_t)((rand()%2 == 0)
    ?  servo_deg_limit[k_duck_servo_id6_max]
    :  servo_deg_limit[k_duck_servo_id6_min]) * rand_amp;

  // 依移動距離動態決定 S-curve 步數
  //   dist < 10° : 15步×8ms ≈ 120ms
  //   dist < 25° : 20步×10ms ≈ 200ms
  //   dist ≥ 25° : 28步×10ms ≈ 280ms
  int16_t dist2 = abs(target_deg2 - last_deg2);
  int16_t dist6 = abs(target_deg6 - last_deg6);
  int16_t dist  = (dist2 > dist6) ? dist2 : dist6;  // 取較大者為基準
  uint8_t  num_steps;
  uint16_t step_ms;
  if      (dist < 10) { num_steps = 15; step_ms = 8;  }
  else if (dist < 25) { num_steps = 20; step_ms = 10; }
  else                { num_steps = 28; step_ms = 10; }

  // 上下左右同時以 S-curve 移動（同起同到）
  uint8_t  ids[]   = {2, 6};
  int16_t  start[] = {last_deg2, last_deg6};
  int16_t  end[]   = {target_deg2, target_deg6};
  servo_group_move_like_s_curve(ids, start, end, 2, num_steps, step_ms, 1);
  last_deg2 = target_deg2;
  last_deg6 = target_deg6;

  // 隨機開合嘴巴
  if(rand() % 100 < 50){
    test_mouth_quack(-1, 1); // 隨機播放音檔（show_table index 0~3），一次性模式
    pwm_servo_move_to_deg(1,(int8_t) servo_deg_limit[k_duck_servo_id1_min]);
    osDelay(300);
    pwm_servo_move_to_deg(1,(int8_t) servo_deg_limit[k_duck_servo_id1_max]);
  }

  uint16_t delaytime = 500 + rand() % 1501;
  osDelay(delaytime);

  if (++m_stp_cnt >= 4 - (rand() % 3 + 1)) {
    head_motion_init();
    osDelay(100);
    m_stp_cnt = 0;
    last_deg2 = 0;
    last_deg6 = 0;
    set_head_motion_done(1);
  }
  return 0;
}

//動作描述: 頭部前後動作
uint8_t head_motion_normal_swim1(){
  uint8_t ids[]   = {2, 4};
  int16_t start[] = {(int16_t)(servo_init_position[k_duck_servo_id2]), (int16_t)((servo_deg_limit[k_duck_servo_id4_min])*0.5)};
  int16_t end[]   = {(int16_t)(servo_deg_limit[k_duck_servo_id2_max]*0.7), (int16_t)(servo_deg_limit[k_duck_servo_id4_max] * 0.4)};
  for(int i =0 ;i<3;i++){
  servo_group_move_like_first(ids, start, end, 2, 6, 8, 3);//48
  }
  set_head_motion_done(1);
  return 1;
}

//動作描述: 頭部避障動作
uint8_t head_motion_stop(){
    osDelay(rand()%2001);
    set_head_motion_done(1);
    return 1;
}

//動作描述: 非傅立葉喝水
uint8_t head_motion_drink_water(){
  static uint8_t m_stp_cnt = 0;
  uint16_t gap_time1 = 0;
  uint16_t gap_time2 = 0;

  // 馬達3 三等分區間(A=0, B=1, C=2)的浮點邊界
  float id3_min_f = (float)servo_deg_limit[k_duck_servo_id3_min] * 0.7;
  float id3_max_f = (float)servo_deg_limit[k_duck_servo_id3_max] * 0.7;
  float span_f    = id3_max_f - id3_min_f;
  float zone_lo[3] = {
    id3_min_f,                              // Zone A 起點：0%
    id3_min_f + span_f / 3.0f,             // Zone B 起點：33%
    id3_min_f + 2.0f * span_f / 3.0f       // Zone C 起點：67%
  };
  float zone_hi[3] = {
    id3_min_f + span_f / 3.0f,             // Zone A 終點：33%
    id3_min_f + 2.0f * span_f / 3.0f,      // Zone B 終點：67%
    id3_max_f                               // Zone C 終點：100%
  };

  // 序列陣列（最多3個區間），僅在第一步初始化
  static uint8_t zone_sequence[3];
  static uint8_t sequence_len;

  if (m_stp_cnt == 0) {
    // 隨機選起始區間
    uint8_t start = rand() % 3; // 0=A, 1=B, 2=C

    if (start == 0) {           // A 起始：AB / AC / ABC
      uint8_t pick = rand() % 3;
      if (pick == 0) {          // AB
        zone_sequence[0] = 0; zone_sequence[1] = 1;
        sequence_len = 2;
      } else if (pick == 1) {   // AC
        zone_sequence[0] = 0; zone_sequence[1] = 2;
        sequence_len = 2;
      } else {                  // ABC
        zone_sequence[0] = 0; zone_sequence[1] = 1; zone_sequence[2] = 2;
        sequence_len = 3;
      }
    } else if (start == 1) {    // B 起始：BA / BC
      uint8_t pick = rand() % 2;
      if (pick == 0) {          // BA
        zone_sequence[0] = 1; zone_sequence[1] = 0;
        sequence_len = 2;
      } else {                  // BC
        zone_sequence[0] = 1; zone_sequence[1] = 2;
        sequence_len = 2;
      }
    } else {                    // C 起始：CB / CA / CBA
      uint8_t pick = rand() % 3;
      if (pick == 0) {          // CB
        zone_sequence[0] = 2; zone_sequence[1] = 1;
        sequence_len = 2;
      } else if (pick == 1) {   // CA
        zone_sequence[0] = 2; zone_sequence[1] = 0;
        sequence_len = 2;
      } else {                  // CBA
        zone_sequence[0] = 2; zone_sequence[1] = 1; zone_sequence[2] = 0;
        sequence_len = 3;
      }
    }
  }

  // 取得本次呼叫對應的區間，在區間內隨機取馬達3角度
  uint8_t cur_zone = zone_sequence[m_stp_cnt];
  float   ratio3   = (float)(rand() % 101) / 100.0f;
  int8_t  deg3     = (int8_t)(zone_lo[cur_zone] + ratio3 * (zone_hi[cur_zone] - zone_lo[cur_zone]));

  // 先定位馬達3頭部轉向
  pwm_servo_move_to_deg(3, deg3);
  osDelay(100);

  // 馬達2,4（頭往下）+ 馬達1（嘴打開）同步啄水動作（去程）
  gap_time1 = rand() % 10 + 1; 
  gap_time2 = rand() % 3 + 1;
  uint8_t  ids[]       = {2, 4, 1};
  int16_t  start_deg[] = {servo_init_position[k_duck_servo_id2],
                           servo_deg_limit[k_duck_servo_id4_min] * 0.5,
                           servo_deg_limit[k_duck_servo_id1_max]};
  int16_t  end_deg[]   = {servo_deg_limit[k_duck_servo_id2_min],
                           servo_deg_limit[k_duck_servo_id4_max],
                           servo_deg_limit[k_duck_servo_id1_min] * 0.7};
  servo_group_move_like_first(ids, start_deg, end_deg, 3, gap_time1, gap_time2, 1);
  
  //快速啄水動作
  if (rand() % 100 < 50) {
    uint8_t jitter_pts   = 3 + (rand() % 3);  // 3~5 個位置點
    uint8_t jitter_times = 2 + (rand() % 2);  // 每點啄水 2~3 次

    for (uint8_t j = 0; j < jitter_pts; j++) {
      // 同一個 ratio 控制馬達 2、4 的下頭幅度（0%~100%）
      float   jitter_ratio = (float)((rand() % 6)*0.2);
      int16_t jit_deg2 = (int16_t)(servo_deg_limit[k_duck_servo_id2_min] * jitter_ratio);
      int16_t jit_deg4 = (int16_t)(servo_deg_limit[k_duck_servo_id4_max] * jitter_ratio);

      // 馬達 3：在當前區間內隨機取微調角度
      float   ratio3   = (float)(rand() % 6) * 0.2f;
      int16_t jit_deg3 = (int16_t)(zone_lo[cur_zone] + ratio3 * (zone_hi[cur_zone] - zone_lo[cur_zone]));

      pwm_servo_move_to_deg(1, (int8_t)servo_init_position[k_duck_servo_id1]);
      pwm_servo_move_to_deg(2, (int8_t)jit_deg2);
      pwm_servo_move_to_deg(4, (int8_t)jit_deg4);
      pwm_servo_move_to_deg(3, (int8_t)jit_deg3);
      osDelay(200);

      // 回到本次基礎下頭姿勢（等待下一個啄水點）
      pwm_servo_move_to_deg(1, (int8_t)(servo_deg_limit[k_duck_servo_id1_min] * 0.7f));
      pwm_servo_move_to_deg(2, (int8_t)end_deg[0]);
      pwm_servo_move_to_deg(4, (int8_t)end_deg[1]);
      pwm_servo_move_to_deg(3, (int8_t)deg3);
      osDelay(200);
    }
  }

  // 動作賦歸（回到起始姿勢，馬達6歸init）
  uint8_t  ret_ids[]   = {2, 4, 1};
  int16_t  ret_start[] = {end_deg[0], end_deg[1], end_deg[2]};
  int16_t  ret_end[]   = {start_deg[0], start_deg[1], start_deg[2]};
  servo_group_move_like_first(ret_ids, ret_start, ret_end, 3, 5, 5, 1);
  pwm_servo_move_to_deg(3, (int8_t)servo_init_position[k_duck_servo_id3]);
  osDelay(300);
  
  // 序列結束：detach 馬達並通知完成
  if (++m_stp_cnt >= sequence_len) {
    m_stp_cnt = 0;
    set_head_motion_done(1);
  }
  return 0;
}

//動作描述: 梳理羽毛
uint8_t head_motion_preening(){
  // 三軸馬達起始角度（從初始位置出發）
  uint8_t  ids[]   = {6, 3, 2};
  int16_t  start[] = {
    (int16_t)(servo_init_position[k_duck_servo_id6]),
    (int16_t)(servo_init_position[k_duck_servo_id3]),
    (int16_t)(servo_init_position[k_duck_servo_id2])
  };
  
  // end1：逆時針（左側），end2：順時針（右側）
  int16_t end1[] = {
    (int16_t)(servo_deg_limit[k_duck_servo_id6_max]),
    (int16_t)(servo_deg_limit[k_duck_servo_id3_min] * 0.0f),
    (int16_t)(servo_deg_limit[k_duck_servo_id2_min])
  };
  int16_t end2[] = {
    (int16_t)(servo_deg_limit[k_duck_servo_id6_min]),
    (int16_t)(servo_deg_limit[k_duck_servo_id3_max] * 0.0f),
    (int16_t)(servo_deg_limit[k_duck_servo_id2_min])
  };

  // 隨機決定梳理方向
  uint8_t go_left = (rand() % 2 == 0);

  int16_t shake_center;
  float i = 0.5f + (rand() % 4) * 0.1f; // 0~1 隨機浮點數
  if (go_left) {
    servo_group_move_like_s_curve(ids, start, end1, 3, 25, 8, 1);
    shake_center = (int16_t)(servo_deg_limit[k_duck_servo_id3_min] * i);
  } else {
    servo_group_move_like_s_curve(ids, start, end2, 3, 25, 8, 1);
    shake_center = (int16_t)(servo_deg_limit[k_duck_servo_id3_max] * i);
  }

  osDelay(100);

  int16_t shake_offset;
  if (go_left) {
    shake_offset = (int16_t)(servo_deg_limit[k_duck_servo_id3_min] * 0.2f);
    if (shake_offset == 0) shake_offset = 2;
  } else {
    shake_offset = (int16_t)(servo_deg_limit[k_duck_servo_id3_max] * 0.2f);
    if (shake_offset == 0) shake_offset = 2;
  }

  // 執行 5 次左右抖動（模擬鴨子梳羽毛的快速擺動）
  uint8_t  ids2[]  = {3};
  int n = rand() % 3 + 5; // 抖動次數：5~7次
    for (int i = 0; i < n; i++) {
    // 抖動至 shake_center + offset
      int16_t shk_pos_a = shake_center + shake_offset;
      int16_t shk_pos_b = shake_center - shake_offset;
      int16_t shake_start[] = {shk_pos_a};
      int16_t shake_end[]   = {shk_pos_b};
      servo_group_move_like_first(ids2, shake_start, shake_end, 1, 2, 2, 3);
      osDelay(50);
    }

  // 回到中心位置
  pwm_servo_move_to_deg(3, (int8_t)shake_center);
  osDelay(200);
  // 回到初始位置
  int16_t id3_end_arr[]  = { shake_center };
  int16_t id3_init_arr[] = { servo_init_position[k_duck_servo_id3] };
  servo_group_move_like_s_curve(ids2, id3_end_arr, id3_init_arr, 1, 25, 8, 1);
  osDelay(100);

  set_head_motion_done(1); // 動作完成
  return 1;
}

//動作描述: 脖子往前伸
uint8_t head_motion_stretch_forward(){
  uint8_t ids[]   = {2, 4};
  int16_t start[] = {(int16_t)(servo_init_position[k_duck_servo_id2]), (int16_t)((servo_deg_limit[k_duck_servo_id4_min])*0.5)};
  int16_t end[]   = {(int16_t)(servo_deg_limit[k_duck_servo_id2_max]*0.7), (int16_t)(servo_deg_limit[k_duck_servo_id4_max] * 0.8)};

  static uint8_t is_extended = 0;  // 0 = 縮回位置，1 = 已伸出

  if (!is_extended) {
    // 尚未伸出：執行去程 start → end
    head_motion_init();
    osDelay(100);
    servo_group_move_like_first(ids, start, end, 2, 6, 8, 1);
    is_extended = 1;
  }

  if (m_motion != k_motion_go_straight) {
    // 已離開直走模式：執行回程 end → start，通知動作完成
    servo_group_move_like_first(ids, end, start, 2, 6, 8, 1);
    is_extended = 0;
    set_head_motion_done(1);
  }
  // 仍在直走中：保持伸出，等待下一次呼叫檢查
  return 0;
}

extern volatile uint8_t df_uart_busy;       // 傳輸鎖
extern uint8_t df_tx_buf[10];               // DMA 專用緩衝區 (必須是 static)
extern UART_HandleTypeDef huart2;
extern volatile uint8_t g_uart_available;
extern uint8_t quack_enable;                // motion_task改值讓sensor_task知道然後動作

static osTimerId_t          duckTimerHandle;
static osTimerId_t          duckDelayTimerHandle;

uint8_t duck_play_once_mode = 0;

/* Duck 狀態機全域變數（宣告於 motion_engine.h，定義於此） */
volatile DuckState_t duck_state         = DUCK_IDLE;
volatile uint8_t     current_show       = 0;
volatile uint8_t     step_index         = 0;
volatile uint8_t     delay_next_index   = 0;
volatile uint8_t     random_show        = 0;
volatile int8_t      Duck_Handle_Next_Count = 0;
Duck_Delay_t         m_curr_duck_delay  = DUCK_NEXT_NODELAY;
/* ============================================================
 * 節目表（唯一需要改的地方）
 * ============================================================ */

static const DuckShow_t show_table[] = {
  // audio_id;     
  // angle_open;
  // angle_close;
  // open_time_ms;
  // close_time_ms;
  // loop_next;
  // *steps;
  // step_count;
    { 1,  89, -30, 300, 300, NULL,         0  },  
    { 2,  89, -30, 300, 300, NULL,         0  },  
    { 3,  89, -30, 300, 300, NULL,         0  },  
    { 4,   0,   0,   0,   0, seq_special,  9  },

    // [Index 4] 求偶第一階段：音檔 2 (偶爾叫)
    { 2,   0,   0,   0,   0, seq_courtship_phase1, 5 },
    
    // [Index 5] 求偶第二階段：音檔 2 (大聲叫)
    { 2,   0,   0,   0,   0, seq_courtship_phase2, 7 },  
};
#define SHOW_COUNT (sizeof(show_table) / sizeof(show_table[0]))

void Init_Duck_Timer(void) {
    duckTimerHandle = osTimerNew(Duck_Timer_Callback, osTimerOnce, NULL, NULL);
    configASSERT(duckTimerHandle != NULL);
    duckDelayTimerHandle = osTimerNew(Duck_Delay_Callback, osTimerOnce, NULL, NULL);
    configASSERT(duckDelayTimerHandle != NULL);
}
void Duck_Timer_Callback(void *argument) {
    const DuckShow_t *show = &show_table[current_show];

    /* --- 有細膩序列 → 走序列模式 --- */
    if (show->steps != NULL) {
        const DuckStep_t *step = &show->steps[step_index];
        // pwm_servo_move_to_deg(1, step->angle);
        step_index++;

        if (step_index < show->step_count) {
            /* 還有下一步 */
            osTimerStart(duckTimerHandle, step->duration_ms);
        } else {
            /* 序列走完，看 loop_next */
            step_index = 0;
            _Duck_Handle_Next(random_show);
        }
        return;
    }

    /* --- 一般開閉模式 --- */
    switch (duck_state) {
        case DUCK_MOUTH_OPEN:
            // pwm_servo_move_to_deg(1, show->angle_open);
            duck_state = DUCK_MOUTH_CLOSE;
            osTimerStart(duckTimerHandle, show->open_time_ms);
            break;

        case DUCK_MOUTH_CLOSE:
            // pwm_servo_move_to_deg(1, show->angle_close);
            _Duck_Handle_Next(random_show);
            break;

        default:
            break;
    }
}
void Duck_Delay_Callback(void *argument) {
    Duck_Play(delay_next_index);
}

/* loop_next 統一處理，接受 index */
void _Duck_Handle_Next(uint8_t next_index) {
    if (Duck_Handle_Next_Count >= 5 || duck_play_once_mode == 1) {
        duck_state = DUCK_IDLE;
        Duck_Handle_Next_Count = 0;  // 記得重置，否則下次不能再播
        return;
    }
    Duck_Handle_Next_Count++;
    uint32_t delay = duck_delay_ms[m_curr_duck_delay];//0 無延遲
    // uint32_t delay = 1000U;
    delay_next_index = next_index;  // ← 先記好

    if (delay > 0) {
        /* 有延遲：交給延遲 Timer，時間到再呼叫 Play */
        osTimerStart(duckDelayTimerHandle, delay);
    } else {
        Duck_Play(next_index);
    }
}

void Duck_Stop(void) {
    osTimerStop(duckTimerHandle);
    duck_state = DUCK_IDLE;
    step_index = 0;
    // pwm_servo_move_to_deg(1,0);
}

void Duck_Play(uint8_t show_index) {
    if (show_index >= SHOW_COUNT) return;

    Duck_Stop();
    current_show = show_index;
    step_index   = 0;

    const DuckShow_t *show = &show_table[show_index];
    // 修正：改全域變數，不要宣告區域變數
    // random_show = (uint8_t)(rand() % SHOW_COUNT);


    if (show->audio_id != 0) {//叫聲
        DF_Send(0x03, show->audio_id);
    }

    // duck_state = DUCK_MOUTH_OPEN;

    osTimerStart(duckTimerHandle, 500U); //呼叫Duck_Timer_Callback
}

void test_mouth_quack(int8_t Specify_Or_Random,uint8_t Once_mode){ //-1為隨機選擇
    // show_table index 0~3 對應音檔 1~4
    uint8_t random_show = (uint8_t)(rand() % 4);
    duck_play_once_mode = (Once_mode != 0);
    if (Specify_Or_Random >= 0 && Specify_Or_Random < 4) {
        Duck_Play(Specify_Or_Random);
    }
    else {
        Duck_Play(random_show);
      }
}


void auto_headtail_task(void *argument) {
  for (;;) {
    if (fsm_get_opmode() == k_OP_AUTO_MODE) {
      switch (head_motion) {

      case k_head_motion_drink_water:
        head_motion_init();
        osDelay(80);
        // 多步動作，內部自行管理歸位
        head_motion_drink_water();
        break;

      case k_head_motion_preening:
        // 梳羽毛：多馬達協調，需要乾淨起點
        // head_motion_init();
        // osDelay(80);
        head_motion_preening();
        break;

      case k_head_motion_rand_look:
        // 多步動作，內部自行管理歸位
        head_motion_rand_look();
        break;

      case k_head_motion_normal_swim1:
        // 游泳動作：多馬達協調，需要乾淨起點
        head_motion_init();
        osDelay(80);
        head_motion_normal_swim1();
        break;

      case k_head_motion_idle:
        // 避障：需要從中立位置轉頭
        head_motion_stop();
        break;

      case k_head_motion_little_LRlook:
        // 小動作：從當前位置自然接入
        head_motion_LRlook_head();
        break;
      case k_head_motion_little_shake:
        // 小動作：從當前位置自然接入
        head_motion_shake_head();
        break;

      case k_head_motion_little_open_mouth:
        // 只動 motor 1，不需要全局歸位
        head_motion_open_mouth();
        break;

      case k_head_motion_stretch_forward:
        head_motion_stretch_forward();
        break;
    }
    
      // if(rand() % 100 < 60) {
      //   tail_motion_ctrl(2500);
      //   osDelay(10); // I2C 保護
      // }
    }
    osDelay(MOTION_TASK_PERIOD_MS);
  }
}