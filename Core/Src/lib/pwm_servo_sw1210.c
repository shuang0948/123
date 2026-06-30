#include "tim.h"
#include "stm32f3xx_hal.h"

#include "../Inc/battery.h"
#include "pwm_servo.h"
#include "safety.h"

pca9685_handle_t* servo1_handle = NULL;
pca9685_handle_t* servo2_handle = NULL;
static uint8_t pwm_servo_init_succ = 0;

void pwm_servo_init(uint8_t pca_id,pca9685_handle_t* p_handle) {
  if (pca_id == 1) {
    servo1_handle = p_handle;
  } else {
    servo2_handle = p_handle;
  }
  
  pwm_servo_init_succ = 1;
}

int pwm_servo_check_servo_limit_pos(uint8_t id,int8_t deg) {
  int8_t success = 1;
  switch (id)
  {
  case 1:
    if (deg > servo_deg_limit[k_duck_servo_id1_max] || deg < servo_deg_limit[k_duck_servo_id1_min])
      success = -1;
    break;
  case 2:
    if (deg > servo_deg_limit[k_duck_servo_id2_max] || deg < servo_deg_limit[k_duck_servo_id2_min])
      success = -1;
    break;
  case 3:
    if (deg > servo_deg_limit[k_duck_servo_id3_max] || deg < servo_deg_limit[k_duck_servo_id3_min])
      success = -1;
    break;
  case 4:
    if (deg > servo_deg_limit[k_duck_servo_id4_max] || deg < servo_deg_limit[k_duck_servo_id4_min])
      success = -1;
    break;
  case 5:
    if (deg > servo_deg_limit[k_duck_servo_id5_max] || deg < servo_deg_limit[k_duck_servo_id5_min])
      success = -1;
    break;
  case 6:
    if (deg > servo_deg_limit[k_duck_servo_id6_max] || deg < servo_deg_limit[k_duck_servo_id6_min])
      success = -1;
    break;
  case 7:
    if (deg > servo_deg_limit[k_duck_servo_id7_max] || deg < servo_deg_limit[k_duck_servo_id7_min])
      success = -1;
    break;
  case 8:
    if (deg > servo_deg_limit[k_duck_servo_id8_max] || deg < servo_deg_limit[k_duck_servo_id8_min])
      success = -1;
    break;
  default:
    success = -1;
    break;
  }
  // success = 1;
  return success;
}

int8_t servo_offset[8] = {
  DUCK_ID1_OFFSET,
  DUCK_ID2_OFFSET,
  DUCK_ID3_OFFSET,
  DUCK_ID4_OFFSET,
  DUCK_ID5_OFFSET,
  DUCK_ID6_OFFSET,
  DUCK_ID7_OFFSET,
  DUCK_ID8_OFFSET
};

void deg_compensation (uint8_t id,int8_t* deg) {
  id--;
  *deg += servo_offset[id];
}

void pwm_servo_move_to_deg(uint8_t id,int8_t target_deg) {
  
  if (!pwm_servo_init_succ) return;
  if (id == 0) return;
  deg_compensation(id,&target_deg);
  if(pwm_servo_check_servo_limit_pos(id,target_deg) < 0) return;

  id--; //servo id start from 1
  float degree_range = MAX_DEG - MIN_DEG;
  float duty_range =  MAX_DUTY_PERCNTAGE-MIN_DUTY_PERCNTAGE;//0.25-0.5

  float target_duty = 0.0f;

  target_duty = ((float)target_deg - MIN_DEG)/degree_range*duty_range+MIN_DUTY_PERCNTAGE;
  target_duty /= 100;

  if (id >= 0 && id <= 3) {
    pca9685_set_channel_duty_cycle(servo1_handle,(unsigned int) id,target_duty,false);
  } else if (id >= 4 && id <= 7) {
    pca9685_set_channel_duty_cycle(servo2_handle,(unsigned int) id-4,target_duty,false);
  }

}
void pwm_servo_move_to_deg_batch(serve_id_deg_t servo_list[], int servo_list_size) {
  
  float degree_range = MAX_DEG - MIN_DEG;
  float duty_range =  MAX_DUTY_PERCNTAGE-MIN_DUTY_PERCNTAGE;//0.25-0.5
  static float servo_target_deg[8]; //存各馬達角度// 0~3: PCA9685#1, 4~7: PCA9685#2
  uint8_t min_id1 = 3, max_id1 = 0; //找需傳輸的最大最小id
  uint8_t min_id2 = 7, max_id2 = 4;
  bool servo1_update = false;
  bool servo2_update = false;

  if (!pwm_servo_init_succ) return;
  for (int i = 0; i < servo_list_size; i++)

  {
    if (servo_list[i].id == 0) continue;
    deg_compensation(servo_list[i].id,&servo_list[i].deg);
    if(pwm_servo_check_servo_limit_pos(servo_list[i].id,servo_list[i].deg) < 0) continue;
    
    
    servo_list[i].id--; //servo id start from 1
    uint8_t id = servo_list[i].id;
    servo_target_deg[id] = ((float)servo_list[i].deg - MIN_DEG)/degree_range*duty_range+MIN_DUTY_PERCNTAGE;
    servo_target_deg[id] /= 100;

    if (id >= 0 && id <= 3) {
      servo1_update = true;
      if (id < min_id1) min_id1 = id;
      if (id > max_id1) max_id1 = id;   

    } else if (id >= 4 && id <= 7) {
      servo2_update = true;
      if (id < min_id2) min_id2 = id;
      if (id > max_id2) max_id2 = id;   
    }
  
  }

  if(servo1_update){
    int count = max_id1 - min_id1 + 1; //計算要傳幾個馬達角度
    if (count == 1) {//只有一個馬達要更新角度
      pca9685_set_channel_duty_cycle(servo1_handle, min_id1, servo_target_deg[min_id1], false);
    } else { 
      pca9685_set_channel_duty_cycle_batch(servo1_handle, min_id1, count, &servo_target_deg[min_id1], false);
    }
  }

  if(servo2_update){
    int count = max_id2 - min_id2 + 1;
    if (count == 1) {
      pca9685_set_channel_duty_cycle(servo2_handle, min_id2 - 4, servo_target_deg[min_id2], false);
    } else{
      pca9685_set_channel_duty_cycle_batch(servo2_handle, min_id2 - 4, count, &servo_target_deg[min_id2], false);
    }

  }

}
void pwm_servo_detach(uint8_t id)
{

  if (!pwm_servo_init_succ) return;
  if (id == 0) return;
  id--; // servo id start from 1
  float target_duty = 0.0f;
  
  if (id >= 0 && id <= 3) {
    pca9685_set_channel_duty_cycle(servo1_handle,(unsigned int) id,target_duty,false);
  } else if (id >= 4 && id <= 7) {
    pca9685_set_channel_duty_cycle(servo2_handle,(unsigned int) id-4,target_duty,false);
  }
}

//---------Gravity Driver ------------
static TIM_HandleTypeDef *gm_htim;

static e_gravity_sensor_stat_t m_grav_sens_stat = k_grav_sen_no_toggle;
static uint8_t lmt_gpio_f = 0;
static e_gravity_cmd_t m_gravity_last_cmd = k_gravity_cmd_done;
static uint32_t gm_move_times = 0;
uint8_t get_limit_stat () {
  return m_grav_sens_stat;
}

void GM_Init(TIM_HandleTypeDef *htim) {
    gm_htim = htim;
    HAL_TIM_PWM_Start(gm_htim, TIM_CHANNEL_1);
    GM_Balance();
}

GPIO_PinState limit_sw_front_toggled() {
  lmt_gpio_f = HAL_GPIO_ReadPin(LIMMIT_FRONT_GPIO_Port,LIMMIT_FRONT_Pin);
  if (lmt_gpio_f) m_grav_sens_stat = k_grav_sen_f_toggle;
  else m_grav_sens_stat = k_grav_sen_no_toggle;
  return lmt_gpio_f;
}

 //SAVOX
// uint16_t GM_CCR_F = 1150;
// uint16_t GM_CCR_M = 1500;
// uint16_t GM_CCR_B = 1850;

 // GS Power
uint16_t GM_CCR_F = 2400;
uint16_t GM_CCR_M = 2200;
uint16_t GM_CCR_B = 2000;

void GM_Forward() {
  TIM4->CCR1 = GM_CCR_F;
}

void GM_Backward() {
  TIM4->CCR1 = GM_CCR_B;

}

void GM_Balance() {
  TIM4->CCR1 = GM_CCR_M;
}

uint16_t get_gm_distance_ms (uint16_t *dis_ms) {
  dis_ms[0] = 0;
  dis_ms[1] = 0;
}

uint8_t gm_motion_done = 1;
void insert_gravity_cmd(e_gravity_cmd_t cmd) {

  if (!gm_motion_done) return;
  if (get_bat_stat() == k_bat_low_stat) cmd = k_gravity_cmd_floating;
  gm_move_times++;
  gm_motion_done = 0;

  m_gravity_last_cmd = cmd;

  switch (cmd)
  {
  case k_gravity_cmd_floating: 
    GM_Backward();
    break;
  case k_gravity_cmd_diving:   
    GM_Forward();
    break;
  case k_gravity_cmd_balance:  
    GM_Balance();
    break;  
  case k_gravity_cmd_calib:
    GM_Forward();
    osDelay(500);
    GM_Backward();
    osDelay(500);
    break;
  }
  gm_motion_done = 1;

}

e_gravity_cmd_t get_gm_cmd() {
  return m_gravity_last_cmd;
}

uint32_t gm_get_move_times() {
  return m_gravity_last_cmd;
}

void update_charge_gpio(uint8_t charging) {
  if(charging){
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET); // 充電中輸出 0
    // osDelay(5000);
  } else {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET); // 未充電輸出 1 
  }
}