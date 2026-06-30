#ifndef __MOTION_ENGINE_H__
#define __MOTION_ENGINE_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum {
  k_motion_motionless,
  k_motion_go_straight,
  k_motion_float,  
  k_motion_turn_left,
  k_motion_turn_right,
  k_motion_avoid_left,
  k_motion_avoid_right,
  k_motion_stop,
  k_motion_num,
  k_motion_choose,
  k_motion_none
} e_foot_motion_t;

typedef enum {
  k_head_motion_drink_water,
  k_head_motion_preening,
  k_head_motion_rand_look,
  k_head_motion_normal_swim1,
  k_head_motion_idle,
  k_head_motion_little_LRlook,
  k_head_motion_little_shake,
  k_head_motion_little_open_mouth,
  k_head_motion_num,
  k_head_motion_choose,
  k_head_motion_stretch_forward,
} e_head_motion_t;

typedef enum {
  k_amp_big,
  k_amp_middle,
  k_amp_small,
  k_amp_num
} e_motion_amp_t;

typedef enum {
  k_fourier_fast_straight,
  k_fourier_straight,
  k_fourier_slow_straight,
  k_fourier_big_turn,
  k_fourier_turn,
  k_fourier_small_turn,
  k_basic_sine_fast_straight,
  k_basic_sine_straight,
  k_basic_sine_slow_straight
} e_motion_set_t;

typedef enum {
  k_turn_dir_right,
  k_turn_dir_left,
  k_dir_num
} e_motion_turn_dir;

typedef struct _st_tail_motion_para_t
{
  uint8_t Amppt; //motion amplitude(degree)
  uint8_t n; //sub_motion index
  uint8_t N; //the number of all sub_motion (100ms * N)
  double w;
  uint16_t intvl_time_ms; //time interval between 2 motion
} tail_motion_para_t;

typedef struct _st_sp_motion_para_t
{
  uint8_t delta_deg;
  float front_limit_para;
  float back_limit_para;
  uint8_t wait_time_cnt;
} sp_motion_para_t;

typedef struct _st_avoid_motion_para_t
{
  uint8_t Amppt; //motion amplitude(degree)
  uint8_t n; //sub_motion index
  uint8_t N; //the number of all sub_motion (100ms * N)
  uint8_t n1; //the peak angle of sub_motion
  uint16_t intvl_time_ms; //time interval between 2 motion
} avoid_motion_para_t;


typedef enum {
  k_motion_active_mode,
  k_motion_normal_mode,
  k_motion_rest_mode,
  k_motion_mode_num
} e_motion_mode_t;


typedef enum {
    DUCK_IDLE = 0,
    DUCK_MOUTH_OPEN,
    DUCK_MOUTH_CLOSE,
} DuckState_t;

typedef enum {
    DUCK_NEXT_NODELAY = 0,
    DUCK_NEXT_SDELAY,
    DUCK_NEXT_MDELAY,
    DUCK_NEXT_LDELAY,
} Duck_Delay_t;

typedef struct {
    int16_t  angle;
    uint32_t duration_ms;
} DuckStep_t;

typedef struct {
    uint8_t          audio_id;
    int16_t          angle_open;
    int16_t          angle_close;
    uint16_t         open_time_ms;
    uint16_t         close_time_ms;
    const DuckStep_t *steps;
    uint8_t          step_count;
} DuckShow_t;

/* ============================================================
 * 2. 變數和對應表
 * ============================================================ */

static const uint32_t duck_delay_ms[] = {
    [DUCK_NEXT_NODELAY] =    0U,
    [DUCK_NEXT_SDELAY]  =  200U,
    [DUCK_NEXT_MDELAY]  = 1000U,
    [DUCK_NEXT_LDELAY]  = 2000U,
};

extern Duck_Delay_t m_curr_duck_delay;

static const DuckStep_t seq_special[] = {
  // Total 750ms
    { -20	,150 },
    {  40	,100 },
    {  80	,100 },
    {  60	,50  },
    {  70	,100 },
    {  50	,50  },
    {  70	,100 },
    {  30	,50  },
    { -20	,50  },
};

static const DuckStep_t seq_courtship_phase1[] = {
    {  15, 400 },
    { -15, 400 },
    {  20, 400 },
    { -20, 400 },
    {   0, 200 }
};

/* 第二階段：左右大幅擺動 (50° ~ 70°)，速度加快以表現激動 */
static const DuckStep_t seq_courtship_phase2[] = {
    {  50, 150 },
    { -50, 150 },
    {  70, 150 },
    { -70, 150 },
    {  60, 150 },
    { -60, 150 },
    {   0, 300 }
};

void change_motion_amp();
e_motion_amp_t get_motion_amp();
void change_foot_motion(e_foot_motion_t motion);
void change_head_motion(e_head_motion_t motion);
void enable_js_factory_test (uint8_t en);
void set_motion_mode_to_eeprome(e_motion_mode_t tar_mode);
e_motion_mode_t get_motion_mode ();
uint8_t get_avoid_motion_done ();
void set_avoid_motion_done (uint8_t motion_done);
uint8_t get_head_motion_done ();
void set_head_motion_done (uint8_t motion_done);
void set_motion_mode(e_motion_mode_t tar_mode);
uint8_t little_rand_motion(void);

void Duck_Timer_Callback(void *argument);
void Duck_Delay_Callback(void *argument);
void Duck_Stop(void);
void Duck_Play(uint8_t show_index);
void _Duck_Handle_Next(uint8_t next_index);
void Init_Duck_Timer(void);
void test_mouth_quack(int8_t Specify_Or_Random,uint8_t Once_mode);
Duck_Delay_t duck_get_delay_mode(void);
void duck_set_delay_mode(Duck_Delay_t new_delay);

extern const uint16_t MOTION_TURN_INTERVAL_MS[k_motion_mode_num];
extern const uint16_t MOTION_STRAIGHT_INTERVAL_MS[k_motion_mode_num];
extern const double motion_para_active[12][4];
extern const double motion_para_normal[12][4];
extern const double motion_para_rest[12][4];
extern double *Motion_para;
extern avoid_motion_para_t avoid_para[k_amp_num];
extern tail_motion_para_t tail_para[k_amp_num];
extern sp_motion_para_t sp_motion_para[k_amp_num];
extern tail_motion_para_t shake_head_para[k_amp_num];
extern uint8_t head_state_Probability[k_head_motion_num+1][k_head_motion_num];
extern e_foot_motion_t m_motion;

extern volatile DuckState_t duck_state;
extern volatile uint8_t     current_show;
extern volatile uint8_t     step_index;
extern volatile uint8_t     delay_next_index;
// static volatile uint8_t random_next;
extern volatile uint8_t     random_show;
extern volatile int8_t      Duck_Handle_Next_Count;

extern uint8_t duck_play_once_mode;

#ifdef __cplusplus
}
#endif
#endif /*__MOTION_ENGINE_H__ */