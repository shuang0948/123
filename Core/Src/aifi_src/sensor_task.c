/*
brief: 
1. LED and Gravity servo control.
2. read IR sensor and produce Automotion parameter.
*/

#include "aifi_task.h"
#include "../Inc/motion_engine.h"
#include "../Inc/aifi_inc/aifi_config.h"
#include "../Inc/fsm.h"
#include "../Src/lib/FLASH_PAGE_F1.h"
#include "../Inc/imu_icm20948.h"
#include "led_ws2812.h"
#include "pwm_servo.h"
#include "../Inc/aifi_inc/ui.h"
#include "../../Core/Src/lib/pwm_controller_pca9685.h"
#include "current_sensor_ina226.h"
#include "../Inc/sys_time.h"

uint8_t water_detect ();

/* 前向宣告（定義在本檔下方，但在 sensor_task 中提前呼叫） */
void     GM_auto_control(void);
void     avoid_motion_table(e_foot_motion_t* judge_rsult);
void     Auto_motion(void);
void     ramdon_motion_mode(void);
void     foot_markov(void);
void     head_markov(void);

#define SENSOR_TASK_PERIOD_MS 10

ImuData_t _imu_data;
e_obst_stat obst_stat_now = k_obst_stat_none;
e_obst_stat obst_stat_last = k_obst_stat_none;
e_ir_sensor_t ir_start_calib = k_ir_none;
uint8_t LR_random = 0;

static pca9685_handle_t pca1_handle = {
    .i2c_handle = &hi2c2,
    .device_address = PCA1_I2C_ADDR,
    .inverted = 0
};

static pca9685_handle_t pca2_handle = {
    .i2c_handle = &hi2c2,
    .device_address = PCA2_I2C_ADDR,
    .inverted = 0
};

void pca_controller_init() {
  pca9685_init(&pca1_handle,PWM_FREQ);
  pca9685_init(&pca2_handle,PWM_FREQ);
  pwm_servo_init(1,&pca1_handle);
  pwm_servo_init(2,&pca2_handle);
}
extern void GM_Forward();
void aifi_initial() {
//----Gravity Servo init motion----
  insert_gravity_cmd(k_gravity_cmd_calib);
  enable_bat_led();
//----Tail init motion-----
  lora_init();
  ICM_Init(&hi2c1, 0x69, &_imu_data);
  ICM_PowerOn();
  ICM_CalibrateGyroBias_Stats(500); // 2000
  ICM_UpdateData();
  JS_Power_On();
  HAL_GPIO_WritePin(JOINT_MOTOR_PWR_EN_GPIO_Port, JOINT_MOTOR_PWR_EN_Pin, GPIO_PIN_SET);
  //pca_controller_init();
  // insert_gravity_cmd(k_gravity_cmd_calib);
  for (uint8_t id = 0; id < 6; id++) {
    pwm_servo_move_to_deg(id+1,0);
    osDelay(100);
  }
  //特例
  pwm_servo_move_to_deg(7, 0);
  osDelay(100);
  pwm_servo_move_to_deg(8, 21);
  osDelay(100);
  osDelay(500);

  ina226_init( 2, 0.01, 8);
  fsm_set_opmode(k_OP_CALIBRATION_MODE);
  osDelay(500);

  for (uint8_t id = 0; id < 8; id++) {
    pwm_servo_detach(id+1);
    osDelay(100);
  }

  uint32_t eeprom_motion_mode = 0;
  eeprom_read_data (&eeprom_motion_mode, k_eeprom_id_motion_mode);
  if (eeprom_motion_mode >= k_motion_mode_num) eeprom_motion_mode = k_motion_normal_mode;
  set_motion_mode_to_eeprome((uint8_t)eeprom_motion_mode);
  osDelay(500);

  /* 通知 ui_task 初始化已完成，允許開始 blocking LoRa receive */
  set_system_init_done(1);
}

void start_calib_ir(e_ir_sensor_t target_ir) {
  ir_start_calib = target_ir;
}

uint8_t gm_test_en = 0;
void enable_gm_factory_test (uint8_t en) {
  gm_test_en = en;
}

static uint8_t gm_factory_cmd_cnt = 0;
static uint8_t gm_factory_cmd_flag = 0;
static void gm_factory_test () {
  if (++gm_factory_cmd_cnt >= 2500/SENSOR_TASK_PERIOD_MS) {
    gm_factory_cmd_cnt = 0;
    if (gm_factory_cmd_flag) {
      insert_gravity_cmd(k_gravity_cmd_floating);
      gm_factory_cmd_flag = 0;
    } else {
      insert_gravity_cmd(k_gravity_cmd_diving);
      gm_factory_cmd_flag = 1;
    }
  }
}

// volatile static int8_t servo_test[k_duck_servo_num] = {
//   DUCK_INIT_ANGLE_ID1,
//   DUCK_INIT_ANGLE_ID2,
//   DUCK_INIT_ANGLE_ID3,
//   DUCK_INIT_ANGLE_ID4,
//   DUCK_INIT_ANGLE_ID5,
//   DUCK_INIT_ANGLE_ID6,
//   DUCK_INIT_ANGLE_ID7,
//   DUCK_INIT_ANGLE_ID8
// };

volatile int8_t servo_test_id1 = -30;
volatile int8_t servo_test_id2 = -30;
volatile int8_t servo_test_id3 = 0;
volatile int8_t servo_test_id4 = 0;
volatile int8_t servo_test_id5 = 10;
volatile int8_t servo_test_id6 = 10;
volatile int8_t servo_test_id7 = -25;
volatile int8_t servo_test_id8 = DUCK_INIT_ANGLE_ID8;

volatile uint8_t detach = 1;
void servo_test_function () {

  pwm_servo_move_to_deg(1,(int8_t) servo_test_id1);
  pwm_servo_move_to_deg(2,(int8_t) servo_test_id2);
  pwm_servo_move_to_deg(3,(int8_t) servo_test_id3);
  pwm_servo_move_to_deg(4,(int8_t) servo_test_id4);
  pwm_servo_move_to_deg(5,(int8_t) servo_test_id5);
  pwm_servo_move_to_deg(6,(int8_t) servo_test_id6);
  pwm_servo_move_to_deg(7,(int8_t) servo_test_id7);
  pwm_servo_move_to_deg(8,(int8_t) servo_test_id8);

  osDelay(300);

  if (detach) {
    for (uint8_t id = 0; id < 8; id++) {
      pwm_servo_detach(id+1);
      osDelay(100);
    }
  }
}

// // --- 全域變數 ---
volatile uint8_t df_uart_busy = 0; // 傳輸鎖
volatile uint8_t df_tx_buf[10];      // DMA 專用緩衝區 (必須是 static)
extern UART_HandleTypeDef huart2;
extern volatile uint8_t g_uart_available;
uint8_t quack_enable = 0;// motion_task改值讓sensor_task知道然後動作
extern volatile uint8_t g_uart_available; // 引用 battery.c 的旗標
// Send UART message with DMA
void DF_Send(uint8_t cmd, uint16_t param) {//0x06改聲音 max40  0x03播音檔
    if (!g_uart_available || df_uart_busy) return;

    uint16_t checksum = 0xFFFF - (0xFF + 0x06 + cmd + 0x00 + (param >> 8) + (param & 0xFF)) + 1;
    df_tx_buf[0] = 0x7E; df_tx_buf[1] = 0xFF; df_tx_buf[2] = 0x06; df_tx_buf[3] = cmd;
    df_tx_buf[4] = 0x00; df_tx_buf[5] = param >> 8; df_tx_buf[6] = param & 0xFF;
    df_tx_buf[7] = checksum >> 8; df_tx_buf[8] = checksum & 0xFF; df_tx_buf[9] = 0xEF;

    df_uart_busy = 1; // 上鎖
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&huart2, df_tx_buf, 10);
    // if (HAL_UART_Transmit_DMA(&huart2, df_tx_buf, 10) != HAL_OK) {
    //     df_uart_busy = 0; // 啟動失敗則解鎖
    // }
    if (status != HAL_OK) {
      // 強制把 busy 鎖頭打開，不讓它卡死在 1
      df_uart_busy = 0; 
      
      // 如果真的是硬體錯誤，強制把 UART 重設回「準備好」的狀態
      if (status == HAL_ERROR) {
          huart2.gState = HAL_UART_STATE_READY; //強制拉回Ready 
      }
    }
}

void sensor_task(void *argument) {

  pca_controller_init();
  aifi_initial();
  uint32_t last_lora_send_time = osKernelSysTick();
  static uint8_t test_mode_tx_cnt = 0;
  static uint8_t skip_tx_cnt = 0;
  while(1){
    if (fsm_get_opmode() != k_OP_CALIBRATION_MODE) {
      // servo_test_function ();
    }
    
    pm_runner();
    Read_IR();
    ICM_UpdateData();
    limit_sw_front_toggled();
    if (water_detect()) {
      HAL_GPIO_WritePin(JOINT_MOTOR_PWR_EN_GPIO_Port, JOINT_MOTOR_PWR_EN_Pin, GPIO_PIN_RESET);
      power_off(k_pwr_off_src_water);
    }

    if (fsm_get_opmode() == k_OP_FACTORY_TEST_MODE && gm_test_en) {
      gm_factory_test();
    } else if (fsm_get_opmode() == k_OP_CALIBRATION_MODE) {
      switch (ir_start_calib) {
        case k_ir_left:  IR_calibration_process(k_ir_left);  break;
        case k_ir_right: IR_calibration_process(k_ir_right); break;
        case k_ir_front: IR_calibration_process(k_ir_front); break;
        }
        ir_start_calib = k_ir_none;
    } else if (fsm_get_opmode() == k_OP_AUTO_MODE) {
      
      GM_auto_control();

      if (get_avoid_motion_done()) {

        e_foot_motion_t avoid_motion = k_motion_none;

        avoid_motion_table(&avoid_motion);
        if (avoid_motion != k_motion_none) {
          set_avoid_motion_done(0);
          change_foot_motion(avoid_motion);
          // change_head_motion(k_head_motion_avoid); 
        } else {
          Auto_motion();
          // head_markov();
          // foot_markov();
        }
      }
      if(m_motion == k_motion_go_straight){
        change_head_motion(k_head_motion_stretch_forward);
        set_head_motion_done(0);
      }else{
        head_markov();
      }
    }

    osDelay(SENSOR_TASK_PERIOD_MS);

  }

}

uint16_t floor_time = 0;
uint16_t balance_time = 0;
uint16_t floating_time = 0;

uint8_t en_grav_float = 0;
uint8_t en_grav_balance = 0;

/*------------old tail version--------------*/
// const uint16_t BUTTOM_SWIM_TIME_MS = 5000;
// const uint16_t BALANCE_SWIM_TIME_MS = 5000;
// const uint16_t FLOAT_SWIM_TIME_MS = 10000;
/*------------new tail version---------------*/
const uint16_t BUTTOM_SWIM_TIME_MS = 10000;
const uint16_t BALANCE_SWIM_TIME_MS = 10000;
const uint16_t FLOAT_SWIM_TIME_MS = 8000;

void GM_auto_control() {

  en_grav_float = 0;
  en_grav_balance = 0;

  if (en_grav_float) {
    floor_time = 0;
    insert_gravity_cmd(k_gravity_cmd_floating);
  } else if (en_grav_balance) {
    floating_time = 0;
    insert_gravity_cmd(k_gravity_cmd_balance);
  } else {
    balance_time = 0;
    insert_gravity_cmd(k_gravity_cmd_diving);
  }
}

//----------------------IR sensor read------------------
void avoid_motion_table(e_foot_motion_t* judge_rsult) {

  uint8_t en_random_turn = 0;

  uint8_t ir_detect_f = get_ir_trigg_stat(k_ir_front);
  uint8_t ir_detect_l = get_ir_trigg_stat(k_ir_left);
  uint8_t ir_detect_r = get_ir_trigg_stat(k_ir_right);
  
  if (ir_detect_f && !ir_detect_l && !ir_detect_r) // 前方遇到障礙物 隨機大轉彎
  { 
    // obst_stat_now = k_obst_stat_f;
    // change_avoid_motion_amp(k_amp_big);
    // en_random_turn = 1;
    *judge_rsult =k_motion_turn_right;
  } else if (!ir_detect_f && ir_detect_l && !ir_detect_r) // 左遇到障礙物 小右轉
  {
    obst_stat_now = k_obst_stat_l;
    change_avoid_motion_amp(k_amp_big);
    *judge_rsult = k_motion_avoid_right;
    
  } else if (!ir_detect_f && !ir_detect_l && ir_detect_r) //右遇到障礙物 小左轉
  {
    obst_stat_now = k_obst_stat_r;
    change_avoid_motion_amp(k_amp_big);
    *judge_rsult = k_motion_avoid_left;
    
  } else if (ir_detect_f && ir_detect_l && !ir_detect_r) //左前遇到障礙物 大右轉
  {
    obst_stat_now = k_obst_stat_fl;
    change_avoid_motion_amp(k_amp_big);
    *judge_rsult = k_motion_avoid_right;
  } else if (ir_detect_f && !ir_detect_l && ir_detect_r) //右前遇到障礙物 大左轉
  {
    obst_stat_now = k_obst_stat_fr;
    change_avoid_motion_amp(k_amp_big);
    *judge_rsult = k_motion_avoid_left;

  } else if (ir_detect_f && ir_detect_l && ir_detect_r && obst_stat_now != k_obst_stat_none) { //左右前遇到障礙物 隨機大轉 help~
    
    obst_stat_now = k_obst_stat_flr;
    en_random_turn = 1;    
    change_avoid_motion_amp(k_amp_big);
    
  } else if (!ir_detect_f && !ir_detect_l && !ir_detect_r && obst_stat_now != k_obst_stat_none) {  
    obst_stat_now = k_obst_stat_none;
    *judge_rsult = k_motion_none;
  }

  if (obst_stat_last != obst_stat_now) LR_random = rand()%2;
  obst_stat_last = obst_stat_now;
  
  if (en_random_turn == 1) {
    if ( LR_random == 0)      *judge_rsult = k_motion_avoid_left;
    else if ( LR_random == 1) *judge_rsult = k_motion_avoid_right;
  }
  
}

static e_motion_mode_t random_motion_mode = k_motion_normal_mode;
uint32_t last_random_motion_time_ms = 0;
uint16_t random_motion_time_ms[k_motion_mode_num] = {
  [k_motion_active_mode] = 3000,
  [k_motion_normal_mode] = 8000,
  [k_motion_rest_mode] = 8000
};
uint8_t motion_mode_Probability[k_motion_mode_num] = {
  [k_motion_active_mode] = 20,
  [k_motion_normal_mode] = 30,
  [k_motion_rest_mode] = 50
};

void ramdon_motion_mode () {

  uint32_t curr_time_ms = get_sys_time_ms();
  static uint32_t delta_time_ms;
  delta_time_ms = curr_time_ms - last_random_motion_time_ms;

  if (delta_time_ms > random_motion_time_ms[random_motion_mode]) {
    
    uint8_t mode_rslt = rand() % 100;

    if (mode_rslt < motion_mode_Probability[k_motion_active_mode]) {
      random_motion_mode = k_motion_active_mode;
    } else if (mode_rslt >= motion_mode_Probability[k_motion_active_mode] && 
      mode_rslt < (motion_mode_Probability[k_motion_active_mode]+motion_mode_Probability[k_motion_normal_mode])) {
      random_motion_mode = k_motion_normal_mode;
    } else if (mode_rslt >= motion_mode_Probability[k_motion_normal_mode]) {
      random_motion_mode = k_motion_rest_mode;
    }

    set_motion_mode(random_motion_mode);
    last_random_motion_time_ms = curr_time_ms;    
  }
  
}

void Auto_motion() //send parameter :1.bool_status 2.parameters
{ 
  static uint32_t next_state_time = 0;
  static uint8_t motion_count = 0;  // 動作計數器：奇數次直走，偶數次隨機
  static uint8_t motion_state = 0;

  ramdon_motion_mode ();
    para_reflash = false;
    
    uint32_t current_time = get_sys_time_ms();

    if (current_time > next_state_time) {
      motion_count++;
      
      if (motion_count % 2 == 1) {
        // 奇數次：固定直走
        next_state_time = current_time + 2000 + (rand() % 2000);
        change_foot_motion(k_motion_float);
      } else {

        motion_state = rand() % 100;
        if (motion_state < 20) {
          next_state_time = current_time + 5000 + (rand() % 2000);
          change_foot_motion(k_motion_motionless);
        }else if (motion_state >= 20 && motion_state < 70) {
          next_state_time = current_time + 4000 + (rand() % 500);
          change_foot_motion(k_motion_go_straight);
        }else if(motion_state >= 70 && motion_state < 100 ){
          next_state_time = current_time + 2000 + (rand() % 2000);
          change_foot_motion(k_motion_stop);
        // }else if(motion_state >= 60 && motion_state < 80){
        //   next_state_time = current_time + 1000 + (rand() % 500);
        //   change_foot_motion(k_motion_turn_left);
        // }else{
        //   next_state_time = current_time + 1000 + (rand() % 500);
        //   change_foot_motion(k_motion_turn_right);
        }
      }

    }
}

static e_foot_motion_t foot_state = k_motion_none;
static e_head_motion_t head_state = k_head_motion_choose-1;

uint8_t foot_state_Probability[k_head_motion_num+1][k_motion_num] = {
  // 欄位順序：[0]motionless [1]go_straight [2]float [3]turn_left [4]turn_right [5]avoid_left [6]avoid_right [7]stop

  [k_head_motion_drink_water]       = { 40,  0,  0,  0,  0,   0,  60}, //float取消
  [k_head_motion_preening]          = { 100,  0,   0,  0,  0,  0,  0}, 
  [k_head_motion_rand_look]         = { 50,  50,   0,  0,  0,  0,  0}, 
  [k_head_motion_normal_swim1]      = {  0,100,    0,  0,  0,  0,  0}, 
  [k_head_motion_idle]              = { 20,  0,   40, 40,  0,  0,  0}, 
  [k_head_motion_little_LRlook]     = { 50, 50,   0,  0,  0,  0,  0}, 
  [k_head_motion_little_shake]      = { 30, 40,   0,  0,  0,  0,  0}, 
  [k_head_motion_little_open_mouth] = { 14, 14,  14, 14, 14, 14,  16}, 
  [k_head_motion_choose-1]          = {100,  0,   0,  0,  0,  0,  0},  // 第一次選擇 → 不動
};

void foot_markov() {
  uint8_t sum = 0;

  if (get_foot_motion_done()) {   
    // 選擇下一個動作
    uint8_t foot_motion_rslt = rand() % 100;        
    for (int i = 0; i < k_motion_num; i++) {
      sum += foot_state_Probability[head_state][i]; //累加機率找下一個要觸發的動作
      if (foot_motion_rslt < sum) {
        foot_state = i;
        change_foot_motion(foot_state);
        // change_foot_motion(k_motion_go_straight);
        break;
      }
    }
    set_foot_motion_done(0);   
  }   
};
uint8_t head_state_Probability[k_head_motion_num+1][k_head_motion_num] = {
  // 欄位順序：[0]drink_water [1]preening [2]rand_look [3]normal_swim1 [4]idle [5]little_LRlook [6]little_shake [7]little_open_mouth
  // 常態動作(高機率)：rand_look, normal_swim1, idle, little_LRlook, little_open_mouth
  // 稀有動作(低機率)：drink_water, preening, little_shake
  //                                  { 0,  1,   2,  3,  4,  5,  6,  7} // 全部均等機率
  [k_head_motion_drink_water]       = { 20, 5,  30,  0, 15,  5, 25,  0}, // 喝水後 → 多元常態
  [k_head_motion_preening]          = {  0, 10, 30,  0, 30, 10, 20,  0}, // 梳毛後 → 多元常態
  [k_head_motion_rand_look]         = { 10,  5, 50,  0, 10,  5,  0, 20}, // 隨機看後 → 繼續常態
  [k_head_motion_normal_swim1]      = {  0,  0, 20, 30, 30,  0,  0, 20}, // 正常游泳後 → 開嘴/LR機率略高
  [k_head_motion_idle]              = { 33,  8,  0,  0, 33,  8, 16,  2}, // 待機後 → LR機率略高
  [k_head_motion_little_LRlook]     = { 20, 10, 20,  0, 20, 10,  0, 20}, // 左右看後 → 均等常態
  [k_head_motion_little_shake]      = { 30, 13,  7,  7,  7, 21,  0, 15}, // 小搖頭後 → 均等常態
  [k_head_motion_little_open_mouth] = { 10,  0, 22, 20, 22, 24,  2,  0}, // 開嘴後 → 游泳機率略高
  [k_head_motion_choose-1]          = { 10,  0, 20,  8, 22, 20,  2, 20}, // 第一次選擇 → 均等常態
};

void head_markov() {
  uint8_t sum = 0;

  if (get_head_motion_done()) {
    // 選擇下一個主要動作
    uint8_t head_motion_rslt = rand() % 100;        
    for (int i = 0; i < k_head_motion_num; i++) {
      sum += head_state_Probability[head_state][i]; //累加機率找下一個要觸發的動作
      if (head_motion_rslt < sum) {
        head_state = i;
        // head_state = k_head_motion_drink_water;
        change_head_motion(head_state);
        // change_head_motion(k_head_motion_drink_water);
        break;
      }
    }
    set_head_motion_done(0);   
  }   
}


uint8_t water_detect () {

  uint8_t water_in = 0;
  if (HAL_GPIO_ReadPin(WATER_SIG_GPIO_Port, WATER_SIG_Pin)) {
    water_in = 0;
  } else {
    water_in = 1;
  }

  return water_in;
}