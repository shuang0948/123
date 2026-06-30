/*
  * Brief: This file handles AIFI's finite state machines.
  * Author: Alan Yeh
  * Date: 2022.07.23
*/
#include "fsm.h"
#include "battery.h"
#include "../Inc/lora_e32.h"

static e_opmode_t m_curr_opmode = k_OP_MANUAL_MODE;
static e_opmode_t m_last_opmode = k_OP_MANUAL_MODE;
static e_err_code_t m_error_code = k_ERROR_NONE;

void fsm_set_opmode(e_opmode_t target_mode) {

  if (target_mode == m_curr_opmode ) return;
  
  /**/
  if (target_mode == k_OP_AUTO_MODE ) {
    lora_set_ch (7);
  } else {
    uint8_t tar_ch = get_lora_channel();
    lora_set_ch (tar_ch);
  }

  m_last_opmode = m_curr_opmode;
  m_curr_opmode = target_mode;
}

e_opmode_t fsm_get_opmode() {
  return m_curr_opmode;
}

e_opmode_t fsm_last_opmode() {
  return m_last_opmode;
}

void fsm_set_error_code(e_err_code_t error_code) {
  m_error_code = error_code;
}

e_err_code_t fsm_get_error_code() {
  return m_error_code;
}