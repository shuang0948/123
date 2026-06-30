/*
brief: 
1. LoRa recieve data.
2. decode data to motion parameter.
3. all variable
*/


#include "aifi_task.h"
#include "../Inc/aifi_inc/aifi_config.h"
#include "../Inc/motion_engine.h"
//---------Mode-------------
int T_Weight = 1;

int i; //index　動作索引 action index
int n = 0;
int N;
uint16_t turn_intvl_time = 100;
uint16_t straight_intvl_time = 100;
uint16_t position_now;
double theta_last[2]={0,0};

double shift;
double t;
double w_1;
double w_2;
double amppt = 0.0;
double w = 1; //w　之倍數 multiplier
double const Period[8] = {1, 1.7, 1.1, 0.9, 1.8, 1.4, 1.4, 1.3,}; //Cycle time
double const Turn_1[8][12] = {
  //Joint1                          Joint2
  //a0   a1      b1    a2     b2    w     a0    a1    b1      a2     b2    w
  { -7.179, 4.943, -7.129, 2.83, 2.21,  5.441, -10.79, 11.87, 2.871, -0.3988, 0.7081, 6.87}, //1 宇傑實驗
  { -16.28, 11.645, -7.827, 0.162, 3.4,  3.695, -13.521, 15.237, 0.116, -3.366, 1.639, 3.31}, //2 index32
  { -19.29, -8.839, 5.316, 28.546, -3.966,  2.868, -21.045,  19.845, 5.324, 1.309, 5.191, 6.041}, //3 index34
  { -41.67, 3.42, 41.694, 39.179, -1.983,  3.461, -21.326, 29.713, -2.289,  -8.719, 2.647, 5.718}, //4 index35
  { -22.94, 8.692, -0.915,  10.352, 7.372, 4.031, -16.772,  8.282,  0.732, 6.773, 12.2, 3.73}, //5 index37
  { -4.519, -1.237,  -11.979,  7.237, -4.618,  2.69, -13.379, 13.649, 2.415, 0.568, 2.688, 4.747}, //6 index45
  { -678.9, 732.879, 625.876, -51.852,  -314.602,  1.091, -17.559,  21.791 , 1.416, -1.818, 4.982, 4.888}, //7 index48
  { -6.198, 0.37,  -17.031,  6.715, -6.276,  2.737, -15.906,  12.381, -1.375,  3.23, 5.886, 4.974}, //8 index49
};
double const S_1[2][20] = {
  //Joint 1                                                                  //Joint 2
  //a0        //a1          //b1        //a2        //b2         //a3        //b3          //a4        //b4        //w         //a0        //a1          //b1        //a2        //b2         //a3        //b3          //a4        //b4        //w
  { -3.312465891, -0.752097985, -2.910261165, 0.129371098, -6.488593885, 8.080123916, -2.010362741, -4.483814356, 4.45164992, 4.140782487, -4.791578161, -0.484967533, -3.995719208, 6.09271922, -0.258748598, -0.090666236, 9.389359856, 0.057591342, -8.533668428, 4.593799086}, //1
  {0.4521    , 0.3552      , -0.5997     , -0.7238      , -0.7874      , -1.27      , -0.3227     , 0.6053      , -8.1      , 3.98      , 1.356       , 0.9383      , -1.353      , -2.406     , -2.284      , -3.688      , -2.121      , 0.7215      , -21.88     , 3.963}, //2
};
double Period_S[1] = {1.4};

double const S_h[k_head_motion_num - 1][3][9] = {
  // [k_head_motion_drink_water] ={ 
  //   { 58.483237, -6.081631, -11.309548, 0.245514, -4.54158, -1.609204, -1.981213, -1.049593, -1.828217},    //for top3
  //   { 85.780376, -22.889165, -7.661381, 1.5518, 4.836428, -1.60663, 1.974986, 1.527784, 0.244211},     //for down3
  //   { 59.061533, -22.43011, -10.517826, -2.904345, 0.327209, 0.305876, 1.315326, 0.354611, -0.814963}     //for servo5
  // },
  // [k_head_motion_drink_water_deep] = {
  //   { 43.22432, 1.732504, -9.902431, 0.430057, -5.236405, -1.041615, -1.345523, -0.468235, 1.591551},    //for top3
  //   { 54.448888, 4.733543, 0.791644, 2.607237, 1.733284, -2.911644, -0.740576, 1.163201, 1.132545},     //for down3
  //   { 69.009394, -59.447112, 0.645029, 20.191755, -1.662529, -4.290813, 2.197614, -4.609978, -1.283704}     //for servo5
  // },
  // [k_head_motion_raise_up] = {
  //   { 45.890453, -4.479028, -5.744299, -0.761046, 2.75237, -1.40833, 2.401471, -1.656354, -0.014809},    //for top3
  //   { 47.956767, 7.663032, -6.017766, 0.548169, -2.242707, 1.39997, -0.264495, 0.228942, 0.500971},     //for down3
  //   { 20.420801, -11.782074, 9.253787, 0.990461, -4.063303, -0.563916, -0.292109, 0.217454, 0.477916}     //for servo5
  // }
};
double const w_speed[k_head_motion_num - 1][3][4] = {
  //  [k_head_motion_drink_water] ={ 
  //   { 6.848, 13.697, 20.545, 27.394},   //for top3
  //   { 6.848, 20.545, 13.697, 27.394},    //for down3
  //   { 6.848, 13.697, 20.545, 27.394}    //for servo5
  // },
  // [k_head_motion_drink_water_deep] = {
  //   { 5.377, 10.753, 21.507, 16.13},   //for top3
  //   { 10.753, 21.507, 5.377, 37.637},    //for down3
  //   { 5.377, 10.753, 16.13, 21.507}    //for servo5
  // },
  // [k_head_motion_raise_up] = {
  //   { 4.711, 9.422, 14.134, 18.845},   //for top3
  //   { 4.711, 9.422, 23.556, 14.134},    //for down3
  //   { 4.711, 9.422, 18.845, 14.134}    //for servo5
  // }
};
//---------Avoidance mode------------------------------
bool para_reflash = true;


uint8_t drama_index = 0;
double const drama[DRAMA_NUM] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 
                                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

//-----------------------Data decoding---------------------------
void decode_Data() { //store all messages into Data_RF
  // char* p;
  // char buf[0x3F];
  // if (',' == *(++p_data))
  // {
  //   for (int m = 0, mm = 5; m < mm; ++m) //NofData=4, run 4 times
  //   {
  //     for (p = buf, ++p_data; (',' != *p_data) && (-1 != *p_data); ++p, (++p_data)) //see value after ' ,' and stop when next value is ' ,' and store null for ' ,'
  //     {
  //       (*p) = *p_data; //store value if not ' ,'
  //     }
  //     (*p) = '\0'; //' ,' will be store as null
  //     Data_RF[m] = atof(buf);// convert value and null together into integer value and store into array
  //   }
  // }
}
//------------------------------------parameter_determine----------------------------
void parameter_determine() {
  // if (Tail_bool_turn_Left == true)
  // { i =  Data_RF[0] - 1; //the number of movement
  //   amppt = Data_RF[1];//Amppt determine
  //   w = Data_RF[2];
  //   shift = Data_RF[3];
  //   N = Period[i] / w * 10; //cycle time
  //   w_1 =  Turn_1[i][5] * w;
  //   w_2 =  Turn_1[i][11] * w;
  //   n = 0;
  //   ttt = Data_RF[4];
  // }
  // else if (Tail_bool_turn_Right == true)
  // { i =  Data_RF[0] - 1; //the number of movement
  //   amppt = Data_RF[1];//Amppt determine
  //   w = Data_RF[2];// W determine
  //   shift = Data_RF[3];
  //   N = Period[i] / w * 10; //cycle time
  //   w_1 =  Turn_1[i][5] * w;
  //   w_2 =  Turn_1[i][11] * w;
  //   n = 0;
  //   ttt = Data_RF[4];
  // }
  // else if (Tail_bool_straight == true)
  // {
  //   i =  Data_RF[0] - 1; //the number of movement
  //   amppt = Data_RF[1];//Amppt determine
  //   w = Data_RF[2];// W determine
  //   shift = Data_RF[3];
  //   N = Period_S[i] / w * 10;
  //   w_1 =  S_1[i][9] * w;
  //   w_2 =  S_1[i][19] * w;
  //   n = 0;
  //   ttt = Data_RF[4];
  // }
}