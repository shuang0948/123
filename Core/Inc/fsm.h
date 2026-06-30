#ifndef __FSM_H__
#define __FSM_H__

typedef enum {
  k_OP_IDLE_MODE,
  k_OP_CALIBRATION_MODE,
  k_OP_MANUAL_MODE, //not implement yet
  k_OP_AUTO_MODE, //not implement yet
  k_OP_FACTORY_TEST_MODE,
  k_OP_WALL_MODE,
  k_OP_TEST_MODE,
  k_OP_MODE_NUM
} e_opmode_t;

typedef enum {
  k_ERROR_NONE = 0,
  k_ERROR_GAGUE_READ_BAT_CAP_TX = 1,
  k_ERROR_GAGUE_READ_BAT_CAP_RX = 2,
  k_ERROR_GAGUE_READ_BAT_CURR_TX = 3,
  k_ERROR_GAGUE_READ_BAT_CURR_RX = 4,
  k_ERROR_CHRG_SET_CURR_LIMIT = 5,
  k_ERROR_CHRG_WDG_LOCK = 6,
  k_ERROR_CHRG_WDG_UNLOCK = 7,
  K_ERROR_PMIC_SETTING = 8,
  k_ERROR_GRAV_DEVICE_FAIL = 9,
  k_ERROR_JS_ID1_INPUT_VOLT = 10,
  k_ERROR_JS_ID1_OVER_HEAT = 11,
  k_ERROR_JS_ID1_ENCODER = 12,
  k_ERROR_JS_ID1_ELEC_SHOCK = 13,
  k_ERROR_JS_ID1_OVERLOAD = 14,
  k_ERROR_JS_ID2_INPUT_VOLT = 15,//Detects that input voltage exceeds the configured operating voltage	
  k_ERROR_JS_ID2_OVER_HEAT = 16,//Detects that internal temperature exceeds the configured operating temperature
  k_ERROR_JS_ID2_ENCODER = 17,//Detects malfunction of the motor encoder
  k_ERROR_JS_ID2_ELEC_SHOCK = 18, //Detects electric shock on the circuit or insufficient power to operate the motor
  k_ERROR_JS_ID2_OVERLOAD = 19, //Detects that persistent load that exceeds maximum output
  k_ERROR_JS_ID1_DISCONNECT = 20,
  k_ERROR_JS_ID2_DISCONNECT = 21,
  k_ERROR_JS_BOTH_DISCONNECT = 22,
  k_ERROR_JS_ID1_POWER_WIRE_UNSTABLE = 23,
  k_ERROR_JS_ID2_POWER_WIRE_UNSTABLE = 24
} e_err_code_t;

void fsm_set_error_code(e_err_code_t error_code);
e_err_code_t fsm_get_error_code();

void fsm_set_opmode(e_opmode_t target_mode);
e_opmode_t fsm_get_opmode();
e_opmode_t fsm_last_opmode();

#endif /*__FSM_H__*/