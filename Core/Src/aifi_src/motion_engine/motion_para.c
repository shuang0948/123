#include "../Inc/motion_engine.h"

double *Motion_para;
//------------------ SP MOTION PARAMETERS----------------------
sp_motion_para_t sp_motion_para[k_amp_num] = {
    [k_amp_big] = {
        .delta_deg = 15,         // 角度變化速度
        .front_limit_para = 1,  // 前進幅度
        .back_limit_para = 0.95, // 後退幅度
        .wait_time_cnt = 20      // 等待時間
    },
    // [k_amp_big] = {
    //     .delta_deg = 15,         // 角度變化速度
    //     .front_limit_para = 1,   // 前進幅度
    //     .back_limit_para = 0.95, // 後退幅度
    //     .wait_time_cnt = 1       // 等待時間
    // },
    [k_amp_middle] = {.delta_deg = 8, .front_limit_para = 0.5, .back_limit_para = 0.7, .wait_time_cnt = 3},
    [k_amp_small] = {.delta_deg = 4, .front_limit_para = 0.7, .back_limit_para = 0.4, .wait_time_cnt = 5}};

//------------------AVOID MOTION PARAMETERS--------------------
#define C_TYPE_MATH_MODEL_AMP_MAX 70

avoid_motion_para_t avoid_para[k_amp_num] = {
  [k_amp_big] = {
    .Amppt = C_TYPE_MATH_MODEL_AMP_MAX, // amplitude (degree)
    .N = 15,
    .n = 0,
    .n1 = 14,
    .intvl_time_ms = 1
  },
  [k_amp_middle] = {
    .Amppt = C_TYPE_MATH_MODEL_AMP_MAX, // amplitude (degree)
    .N = 30,
    .n = 0,
    .n1 = 25,
    .intvl_time_ms = 1
  },
  [k_amp_small] = {
    .Amppt = C_TYPE_MATH_MODEL_AMP_MAX, // amplitude (degree)
    .N = 30,
    .n = 0,
    .n1 = 25,
    .intvl_time_ms = 1
  }
};

tail_motion_para_t shake_head_para[k_amp_num] = {
  [k_amp_big] = {
    .Amppt = 2, // amplitude (degree) 原5
    .N = 0,
    .n = 0,
    .w = 5, //原4
    .intvl_time_ms = 3000
  },
  [k_amp_middle] = {
    .Amppt = 2.5, // amplitude (degree)
    .N = 0, 
    .n = 0,
    .w = 2,
    .intvl_time_ms = 1000
  },
  [k_amp_small] = {
    .Amppt = 1, // amplitude (degree)
    .N = 0, 
    .n = 0,
    .w = 2,
    .intvl_time_ms = 1000
  }
};
//--------------TAIL MOTION PARA-------------------
tail_motion_para_t tail_para[k_amp_num] = {
  [k_amp_big] = {
    .Amppt = 4, // amplitude (degree) //原5
    .N = 0,
    .n = 0,
    .w = 4,  //原3
    .intvl_time_ms = 3000
  },
  [k_amp_middle] = {
    .Amppt = 2.5, // amplitude (degree)
    .N = 0, 
    .n = 0,
    .w = 3,
    .intvl_time_ms = 1000
  },
  [k_amp_small] = {
    .Amppt = 1, // amplitude (degree)
    .N = 0, 
    .n = 0,
    .w = 1,
    .intvl_time_ms = 1000
  }
};

//-----------------AUTO_MOTION_PARAMETERS--------------------
//-------------ACTIVE----------------
const double motion_para_active[12][4] = {
  //{motion,A,W,shift}
  //1 go straight:
  {1, 2.1, 1.8, 5.5}, //0 直線快
  {1, 1.6, 1.5, 4}, //1 直線中
  {1, 1.2, 1.3, 3.5}, //2 微動
  //2 turn left:
  {2, 3, 1.8, 0}, //3 左轉大
  {2, 2.5, 1.6, 0}, //4 左轉中
  {2, 2, 1.4, 0}, //5 左轉小
  //3 turn right:
  {3, 3, 1.8, 0}, //6 右轉大
  {3, 2.5, 1.6, 0}, //7 右轉中
  {3, 2, 1.4, 0}, //8 右轉小
  //4 Diving down:
  //5 middle:
  //6 floating up:
  {4, 0, 0, 0}, //9 下潛
  {5, 0, 0, 0}, //10 平衡
  {6, 0, 0, 0} //11 上浮
};
//-------------NORMAL------------------
const double motion_para_normal[12][4] = {
  //{motion,A,W,shift}
  //1 go straight:
  {1, 1.8, 1.5, 5.5}, //0 直線快
  {1, 1.5, 1.2, 4}, //1 直線中
  {1, 1.2, 1, 3.5}, //2 微動
  //2 turn left:
  {2, 2.5, 1.4, 0}, //3 左轉大
  {2, 2.3, 1.2, 0}, //4 左轉中
  {2, 1.9, 1, 0}, //5 左轉小
  //3 turn right:
  {3, 2.5, 1.4, 0}, //6 右轉大
  {3, 2.3, 1.2, 0}, //7 右轉中
  {3, 1.9, 1, 0}, //8 右轉小
  //4 Diving down:
  //5 middle:
  //6 floating up:
  {4, 0, 0, 0}, //9 下潛
  {5, 0, 0, 0}, //10 平衡
  {6, 0, 0, 0} //11 上浮
};
//-------------REST------------------
const double motion_para_rest[12][4] = {
  //{motion,A,W,shift}
  //1 go straight:
  {1, 2, 1.3, 5.5}, //0 直線快
  {1, 1.5, 1, 4}, //1 直線中
  {1, 1, 0.7, 3.5}, //2 微動
  //2 turn left:
  {2, 2.7, 1.6, 0}, //3 左轉大
  {2, 2.3, 1.4, 0}, //4 左轉中
  {2, 1.9, 1.3, 0}, //5 左轉小
  //3 turn right:
  {3, 2.7, 1.6, 0}, //6 右轉大
  {3, 2.3, 1.4, 0}, //7 右轉中
  {3, 1.9, 1.3, 0}, //8 右轉小
  //4 Diving down:
  //5 middle:
  //6 floating up:
  {4, 0, 0, 0}, //9 下潛
  {5, 0, 0, 0}, //10 平衡
  {6, 0, 0, 0} //11 上浮
};

//--------------MOTION_TUNE_TEST----------------------
const uint16_t MOTION_TURN_INTERVAL_MS[k_motion_mode_num] = {50,1000,2000};
const uint16_t MOTION_STRAIGHT_INTERVAL_MS[k_motion_mode_num] = {50,1000,1000};