// https://emanual.robotis.com/docs/en/dxl/protocol1/
#ifndef __Joint_SERVO_H__
#define __Joint_SERVO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>
#define JS_NUM_SERVO 2
#define JS_ID_J1 0x01
#define JS_ID_J2 0x02
#define JS_ID_J3 0x03
#define JS_ID_CAST 0xFE
#define OPERATING_MODE_POSITION 0
#define OPERATING_MODE_VELOCITY 1 
typedef enum {
  CTRL_IDX_TORQUE_EN,
  CTRL_IDX_GOAL_POS,
  CTRL_IDX_GOAL_VELOCITY,
  CTRL_IDX_PROFILE_VELOCITY,
  CTRL_IDX_OPERATING_MODE, 
  CTRL_IDX_BAUD_RATE,
  CTRL_IDX_LOCK_FLAG,
  CTRL_IDX_ID,
  CTRL_IDX_MIN_ANGLE_LIMIT,
  CTRL_IDX_MAX_ANGLE_LIMIT,//多圈絕對位置控制設0
  CTRL_IDX_PHASE,
  /* Read only */
  CTRL_IDX_PRESENT_POS,
  CTRL_IDX_PRESENT_SPD,
  CTRL_IDX_PRESENT_CURR,
  CTRL_IDX_PRESENT_VOLT,
  CTRL_IDX_PRESENT_TEMP,
  CTRL_IDX_MOVING_FLAG,
  CTRL_IDX_NUM
} e_js_ctrl_idx;

enum js_inst {
    PING        = 0x01,
    READ        = 0x02,
    WRITE       = 0x03,
    REG_WRITE   = 0x04,
    ACTION      = 0x05,
    FACTORY_RST = 0x06,
    REBOOT      = 0x08,
    SYN_WRITE   = 0x83,
    SYN_READ    = 0X82
};

typedef enum {
  k_read_temp,
  k_read_spd,
  k_read_pos,
  k_read_load,
  k_read_volt
} e_JS_read_error_info;

/*error protect for AX18A*/
typedef enum {
  k_pro_inst_error,
  k_pro_overload_error,
  k_pro_checksum_error,
  k_pro_range_error,
  k_pro_overheat_error,
  k_pro_angle_limit_error,
  k_pro_input_volt_error,
  k_pro_all,
  k_pro_item_num
} e_protect_item;

// 腿部的動作狀態
typedef enum {
    STATE_SWING_BACK,   
    STATE_SWING_FORWARD,
    STATE_IDLE 

} LegState;
// 單一馬達的控制器
typedef struct {
    uint8_t id;
    LegState state;
    uint32_t start_time;
    uint32_t last_cmd_time;
    uint32_t forward_estimated_ms;
    uint32_t back_estimated_ms;
    float blind_ratio;
    bool cmd_sent;

    int16_t pos_front; 
    int16_t pos_back;
    int16_t speed_forward;
    int16_t speed_back;
    uint8_t stop_confirm_count;
} MotorState;

// 用於管理一個完整動作的總控制器
typedef struct {
    uint8_t total_rounds;       // 總共要執行的圈數
    uint8_t round_cnt;          // 目前已完成的圈數

    // 兩個馬達的狀態控制器
    MotorState motor1;
    MotorState motor2;
    int16_t pwm_degree_cnt;

} MotionController_t;

void JS_Init();
void JS_Power_On();
void JS_Power_Off();
void JS_Move_Speed_to_Pos(const uint8_t id, const int16_t pos, const uint16_t speed);
void JS_Protect_en(const uint8_t id,e_protect_item proc_item,uint8_t en);
void JS_update_err_code();
unsigned short update_crc(unsigned short crc_accum, unsigned char *data_blk_ptr, unsigned short data_blk_size);
void JS_check_err_state();
void JS_factory_test_motion();
void JS_Speed_Move(const uint8_t id, const int16_t speed);
void JS_FactoryReset(const uint8_t id);
int JS_Read_Value(uint8_t js_id, uint8_t ctrl_idx, uint8_t* out_buf);
bool Get_Present_Position(uint8_t id, int16_t* out_position);
bool SYNC_Get_Present_Position(int16_t* out_position[2]);
void SYNC_Move_Speed_to_Pos(const int16_t pos[2], const uint16_t speed[2]);
void Set_Operating_Mode(uint8_t id, uint8_t mode);
void Set_motor_baud_rate(uint8_t id, uint8_t mode);
void Set_ID(uint8_t original_id, uint8_t num);
void Set_LockFlag(uint8_t mode);
void Set_MultiTurn_Mode(uint8_t id);
uint8_t Is_Motor_Moving(uint8_t id);
void go_straight(MotionController_t* controller,uint8_t rounds);
uint32_t calc_interval_ms(int16_t now_pos, int16_t goal_pos, uint16_t speed);
void Set_rotate_counter_clock(uint8_t id);

// 位置校準函式
void Set_2048_Pos(uint8_t id);

// 正弦波柔和擺動函式
void go_straight_sine(MotionController_t* controller, uint8_t rounds, int8_t mode);
void turn_right_sine(MotionController_t* controller);
void turn_left_sine(MotionController_t* controller);

#ifdef __cplusplus
}
#endif
#endif /*__Joint_SERVO_H__ */