#ifndef __PMIC_H__
#define __PMIC_H__

#include "stdint.h"

/*
Note.  Alan 20220807

Buck1 -> 5V for Raspberry PI power
Buck2 -> 3V3 for all 3v3 IO
Buck3 -> 3V3 for IR sensor
Buck4 -> 5V for LED(WS2812B),LoRa,Gravity servo,5V IO
*/

/*PMIC_DEFINED*/
#define PMIC_SLAVE_ADDR 0x68

/*Buck1~4 Vref&Vout_select*/
#define PMIC_BUCK1_VOUT_REG 0x02
#define PMIC_BUCK2_VOUT_REG 0x05
#define PMIC_BUCK3_VOUT_REG 0x08
#define PMIC_BUCK4_VOUT_REG 0x0B

#define PMIC_VOUT_SETTING_3V3 0xB7
#define PMIC_VOUT_SETTING_5V 0xF0
/*Buck1~4 other setting*/
#define PMIC_BUCK1_OTHER_SET_REG 0x01
#define PMIC_BUCK2_OTHER_SET_REG 0x04
#define PMIC_BUCK3_OTHER_SET_REG 0x07
#define PMIC_BUCK4_OTHER_SET_REG 0x0A

#define PMIC_BUCK1_OTHER_SET_DATA 0x2B
#define PMIC_BUCK2_OTHER_SET_DATA 0x2D
#define PMIC_BUCK3_OTHER_SET_DATA 0x1F
#define PMIC_BUCK4_OTHER_SET_DATA 0x19
/*Buck1~4 soft start setting*/
#define PMIC_BUCK1_SOFT_START_REG 0x00
#define PMIC_BUCK2_SOFT_START_REG 0x03
#define PMIC_BUCK3_SOFT_START_REG 0x06
#define PMIC_BUCK4_SOFT_START_REG 0x09

#define PMIC_BUCK1_SOFT_START_DATA 0x2B
#define PMIC_BUCK2_SOFT_START_DATA 0x2D
#define PMIC_BUCK3_SOFT_START_DATA 0x1F
#define PMIC_BUCK4_SOFT_START_DATA 0x19
/*System1*/
#define PMIC_SYSTEM1_REG 0x0C
#define PMIC_SYSTEM1_DATA 0xF3
/*System2*/
#define PMIC_SYSTEM2_REG 0x0D
#define PMIC_SYSTEM2_DATA 0xE8 //power switching frequency 1600kHZ
/*System3*/
#define PMIC_SYSTEM3_REG 0x0E
#define PMIC_SYSTEM3_DATA 0x40

typedef enum {
 k_buck_1,
 k_buck_2,
 k_buck_3,
 k_buck_4,
 k_buck_num
} e_pmic_buck_t;

typedef enum {
 k_buck_disable,
 k_buck_enable
} e_buck_stat_t;

uint8_t pmic_init();
uint8_t pmic_setting(e_pmic_buck_t buck, e_buck_stat_t stat);
#endif /* __PMIC_H__ */
