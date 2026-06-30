/*
 * Created on Sat Sep 17 2022
 *
 * Author : A.Yeh
 * Copyright (c) 2022 AIFI
 */

#include "aifi_inc/aifi_config.h"

const e_servo_model SERVO_MODEL = k_SERVO_MODEL_AX_18A;

const uint16_t j1_avoid_spd = 300;
const uint16_t j2_avoid_spd = 310;

const uint16_t j1_avoid_big_amp = 128;
const uint16_t j2_avoid_big_amp = 171;

const uint16_t j1_avoid_small_amp = 103;
const uint16_t j2_avoid_small_amp = 136;

const uint16_t CHRG_LIMIT_CURR_MA = 1500;

const uint8_t GRAVITY_SENSOR_TOGGLE_LEVEL = 0;
const uint8_t GM_SPD = 10;//0~25