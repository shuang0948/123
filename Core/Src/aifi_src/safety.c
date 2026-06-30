#include "safety.h"
#include "current_sensor_ina226.h"

#define SERVO_OC_CNT 5

static float servo_thold_ma[k_duck_servo_num] = {0};
int8_t servo_deg_limit[k_duck_servo_double_num] = {
  [k_duck_servo_id1_max] = MAX_DEG,
  [k_duck_servo_id1_min] = MIN_DEG,
  [k_duck_servo_id2_max] = MAX_DEG,
  [k_duck_servo_id2_min] = MIN_DEG,
  [k_duck_servo_id3_max] = MAX_DEG,
  [k_duck_servo_id3_min] = MIN_DEG,
  
  [k_duck_servo_id4_max] = MAX_DEG,
  [k_duck_servo_id4_min] = MIN_DEG,
  [k_duck_servo_id5_max] = MAX_DEG,
  [k_duck_servo_id5_min] = MIN_DEG,
  [k_duck_servo_id6_max] = MAX_DEG,
  [k_duck_servo_id6_min] = MIN_DEG,
  [k_duck_servo_id7_max] = MAX_DEG,
  [k_duck_servo_id7_min] = MIN_DEG,
  [k_duck_servo_id8_max] = MAX_DEG,
  [k_duck_servo_id8_min] = MIN_DEG
};

int8_t servo_init_position[k_duck_servo_num] = {
  [k_duck_servo_id1] = DUCK_INIT_ANGLE_ID1,
  [k_duck_servo_id2] = DUCK_INIT_ANGLE_ID2,
  [k_duck_servo_id3] = DUCK_INIT_ANGLE_ID3,
  [k_duck_servo_id4] = DUCK_INIT_ANGLE_ID4,
  [k_duck_servo_id5] = DUCK_INIT_ANGLE_ID5,
  [k_duck_servo_id6] = DUCK_INIT_ANGLE_ID6,
  [k_duck_servo_id7] = DUCK_INIT_ANGLE_ID7,
  [k_duck_servo_id8] = DUCK_INIT_ANGLE_ID8
};

static float HEAD_SERVO_THOLD_MA[k_duck_servo_num] = {
  [k_duck_servo_id1] = 1500.0*0.1,
  [k_duck_servo_id2] = 1500.0*0.1,
  [k_duck_servo_id3] = 1500.0*0.2,
  [k_duck_servo_id4] = 1500.0*0.1,
  [k_duck_servo_id5] = 1500.0*0.5,
  [k_duck_servo_id6] = 1500.0*0.1,
  [k_duck_servo_id7] = 1500.0*0.3,
  [k_duck_servo_id8] = 1500.0*0.4
};

void servotest_neck(uint8_t servo_id) {
  uint8_t servo_curr_cnt = 0;
  int8_t deg = 0;
  volatile float servo_curr = 0.0;

  // find limit front.
  while (servo_curr_cnt < SERVO_OC_CNT && deg < 90) {
    
    servo_curr = ina226_get_Current_mA(servo_id);
    if (servo_curr > HEAD_SERVO_THOLD_MA[servo_id-1]) {
      servo_curr_cnt++;
    } else {
      if (servo_curr_cnt > 0 ) servo_curr_cnt--;
      else                     servo_curr_cnt = 0;
      pwm_servo_move_to_deg(servo_id,(int8_t) ++deg);
    }
    osDelay(20);
  }
  servo_curr_cnt = 0;
  deg = servo_deg_limit[servo_id-1];
  pwm_servo_move_to_deg(servo_id,(int8_t) deg);
  // pwm_servo_detach(servo_id);
  osDelay(500);
  // find limit back.
  
}

void servotest_neckNav(uint8_t servo_id) {
  uint8_t servo_curr_cnt = 0;
  int8_t deg = 0;
  volatile float servo_curr = 0.0;

  // find limit front.
  
  while (servo_curr_cnt < SERVO_OC_CNT && deg > -90) {

    servo_curr = ina226_get_Current_mA(servo_id);
    if (servo_curr > HEAD_SERVO_THOLD_MA[servo_id-1]) {
      servo_curr_cnt++;
    } else {
      if (servo_curr_cnt > 0 ) servo_curr_cnt--;
      else                     servo_curr_cnt = 0;
      pwm_servo_move_to_deg(servo_id,(int8_t) --deg);
    }
    osDelay(20);
  }
  // pwm_servo_detach(servo_id);
}

void servo_calib_process(uint8_t servo_id) {
  uint8_t servo_curr_cnt = 0;
  int8_t deg = 0;
  volatile float servo_curr = 0.0;
  int8_t degmax = 90;
  int8_t degmin = -90;
  if(servo_id == 3){
    degmax = 70;
    degmin = -70;
  }
  if(servo_id == 4){
    degmax = 80;
    degmin = -80;
  }
  if(servo_id == 7){
    degmax = 40;
    degmin = -20;
  }
  if(servo_id == 8){
    deg = 21;
    degmax = 40;
    degmin = -20;
  }

  // find limit front.
  while (servo_curr_cnt < SERVO_OC_CNT && deg < degmax) {
    
    servo_curr = ina226_get_Current_mA(servo_id);
    if (servo_curr > HEAD_SERVO_THOLD_MA[servo_id-1]) {
      servo_curr_cnt++;
    } else {
      if (servo_curr_cnt > 0 ) servo_curr_cnt--;
      else                     servo_curr_cnt = 0;
      pwm_servo_move_to_deg(servo_id,(int8_t) ++deg);
    }
    osDelay(20);
  }
  if (servo_id == 8) {
    servo_deg_limit[servo_id-1] = deg;
  } else {
    servo_deg_limit[servo_id-1] = deg-SERVO_OC_CNT;
  }
  servo_curr_cnt = 0;
  pwm_servo_move_to_deg(servo_id,(int8_t) (deg-SERVO_OC_CNT));
  // pwm_servo_detach(servo_id);
  osDelay(800);
  // find limit back.
  while (servo_curr_cnt < SERVO_OC_CNT && deg > degmin){

    servo_curr = ina226_get_Current_mA(servo_id);
    if (servo_curr > HEAD_SERVO_THOLD_MA[servo_id-1]) {
      servo_curr_cnt++;
    } else {
      if (servo_curr_cnt > 0 ) servo_curr_cnt--;
      else                     servo_curr_cnt = 0;
      pwm_servo_move_to_deg(servo_id,(int8_t) --deg);
    }
    osDelay(20);
  }

  if (servo_id == 8) {
    servo_deg_limit[servo_id+7] = deg;
  } else {
    servo_deg_limit[servo_id+7] = deg+SERVO_OC_CNT;
  }
  servo_init_position[servo_id-1] = (servo_deg_limit[servo_id-1]+servo_deg_limit[servo_id+7]) / 2;

  // if (servo_id == 4) servo_init_position[servo_id-1]+=(-7);
  // if (servo_id == 5) servo_init_position[servo_id-1]+=15;
  // if (servo_id == 6) servo_init_position[servo_id-1]+=10;
  // if (servo_id == 7) servo_init_position[servo_id-1]+=(-25);
  pwm_servo_move_to_deg(servo_id,servo_init_position[servo_id-1]);
  osDelay(500);
  // pwm_servo_detach(servo_id);
}

void servo_calib_process_nev(uint8_t servo_id) {
  uint8_t servo_curr_cnt = 0;
  int8_t deg = 0;
  volatile float servo_curr = 0.0;

  while (servo_curr_cnt < SERVO_OC_CNT && deg > -80) {

    servo_curr = ina226_get_Current_mA(servo_id);
    if (servo_curr > HEAD_SERVO_THOLD_MA[servo_id-1]) {
      servo_curr_cnt++;
    } else {
      if (servo_curr_cnt > 0 ) servo_curr_cnt--;
      else                     servo_curr_cnt = 0;
      pwm_servo_move_to_deg(servo_id,(int8_t) --deg);
    }
    osDelay(20);
  }

  if (servo_id == 8) {
    servo_deg_limit[servo_id+7] = deg;
  } else {
    servo_deg_limit[servo_id+7] = deg+SERVO_OC_CNT;
  }
  servo_curr_cnt = 0;
  pwm_servo_move_to_deg(servo_id,(int8_t) (deg-SERVO_OC_CNT));
  // pwm_servo_detach(servo_id);
  osDelay(800);

  // find limit front.
  while (servo_curr_cnt < SERVO_OC_CNT && deg < 0) {
    
    servo_curr = ina226_get_Current_mA(servo_id);
    if (servo_curr > HEAD_SERVO_THOLD_MA[servo_id-1]) {
      servo_curr_cnt++;
    } else {
      if (servo_curr_cnt > 0 ) servo_curr_cnt--;
      else                     servo_curr_cnt = 0;
      pwm_servo_move_to_deg(servo_id,(int8_t) ++deg);
    }
    osDelay(20);
  }
  if (servo_id == 8) {
    servo_deg_limit[servo_id-1] = deg;
  } else {
    servo_deg_limit[servo_id-1] = deg-SERVO_OC_CNT;
  }
  
  
  // find limit back.
  
  servo_init_position[servo_id-1] = (servo_deg_limit[servo_id-1]+servo_deg_limit[servo_id+7]) / 2; //回到最大及最小的中間值
  servo_init_position[servo_id-1] = servo_deg_limit[servo_id-1]; //回到最小值
  // if (servo_id == 4) servo_init_position[servo_id-1]+=(-7);
  // if (servo_id == 5) servo_init_position[servo_id-1]+=15;
  // if (servo_id == 6) servo_init_position[servo_id-1]+=10;
  // if (servo_id == 7) servo_init_position[servo_id-1]+=(-25);
  pwm_servo_move_to_deg(servo_id,servo_init_position[servo_id-1]);
  osDelay(500);
  // pwm_servo_detach(servo_id);
}

int8_t get_gm_servo_position (e_gravity_cmd_t cmd) {
    int8_t rslt = 0;
    
    // if (cmd == k_gravity_cmd_diving) {
    //     rslt = diving_gm;
    // } else if (cmd == k_gravity_cmd_floating) {
    //     rslt = floating_gm;
    // } else if (cmd == k_gravity_cmd_balance) {
    //     rslt = balance_gm;
    // }

    return rslt;
}