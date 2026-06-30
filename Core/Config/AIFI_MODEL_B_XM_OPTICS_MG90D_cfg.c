/*
 * Created on Sun Oct 23 2022
 *
 * Author : A.Yeh
 * Copyright (c) 2022 AIFI
 */

#include "aifi_inc/aifi_config.h"

const e_servo_model SERVO_MODEL = k_SERVO_MODEL_XM430_W210_T;

const uint16_t j1_avoid_spd = 130;
const uint16_t j2_avoid_spd = 135;

const uint16_t j1_avoid_big_amp = 512;
const uint16_t j2_avoid_big_amp = 680;

const uint16_t j1_avoid_small_amp = 412;
const uint16_t j2_avoid_small_amp = 544;

const uint16_t CHRG_LIMIT_CURR_MA = 1500;

const uint8_t GRAVITY_SENSOR_TOGGLE_LEVEL = 0; //OPTICS SENSOR
const uint8_t GM_SPD = 25;//0~25