#ifndef _GAUGE_BQ34Z100G1_H__
#define _GAUGE_BQ34Z100G1_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define GAUGE_ADDRESS  0xAA

extern I2C_HandleTypeDef hi2c1;

typedef enum {
    CNTL = 0x00,
    SOC = 0x02,
    VOLTAGE = 0x08,
    CURRENT = 0x10,
    k_GAGUE_RESET = 0x41,
    k_GAGUE_HEALTH = 0x2e
} Gauge_Cmd;

void Gauge_updateSOC(uint8_t* gauge_soc);
void Gauge_updateVoltage_mv(uint16_t* gauge_voltage_mv);
int8_t Gauge_updateCurrent_mA(int16_t* gauge_current_ma);
void Gauge_update_Healthy_state(uint8_t* gauge_health_percentage);
void Gauge_reset();

#ifdef __cplusplus
}
#endif
#endif /*_GAUGE_BQ34Z100G1_H__ */