#include "../Inc/aifi_inc/qc_test.h"
#include "aifi_task.h"
#include "../Inc/aifi_inc/aifi_config.h"
#include "pwm_servo.h"

void qc_test_joint_servo() {

    pwm_servo_move_to_deg(ID1, FISH_V2_ID1_LIMIT_MAX);
    pwm_servo_move_to_deg(ID2, FISH_V2_ID2_LIMIT_MAX);
    osDelay(1500);
    pwm_servo_move_to_deg(ID1, FISH_V2_ID1_LIMIT_MIN);
    pwm_servo_move_to_deg(ID2, FISH_V2_ID2_LIMIT_MIN);
    osDelay(1500);
}

uint8_t gm_sw_cnt = 0;
e_gravity_cmd_t qc_gm_cmd = k_gravity_cmd_floating;
uint8_t cmd_update = 0;

void qc_test_gravity_motor() {

  if (++gm_sw_cnt > 20) { //excute each 2 sec.
    gm_sw_cnt = 0;
    qc_gm_cmd = (qc_gm_cmd == k_gravity_cmd_floating) ? 
                k_gravity_cmd_diving : k_gravity_cmd_floating;
    cmd_update = 1;
  }

  if (cmd_update == 1) {
    switch (qc_gm_cmd) {
    case k_gravity_cmd_floating:
      GM_Backward();
      cmd_update = 0;
      break;
    case k_gravity_cmd_diving:
      GM_Forward();
      cmd_update = 0;
      break;
    }
  }
}