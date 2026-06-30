/*
* 
Library implementation referece: https://controllerstech.com/interface-ws2812-with-stm32/
*
*/
#ifndef __LED_WS2812_H__
#define __LED_WS2812_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define PI 3.14159265

#define MAX_LED 5
#define USE_BRIGHTNESS 0

#define AIFI_LEFT_EYES_ID 0
#define AIFI_RIGHT_EYES_ID 1
#define AIFI_BODY_LED1_ID 2
#define AIFI_BODY_LED2_ID 3
#define AIFI_FIN_LED_ID 4

typedef enum {
  k_led_src_sw_back,
  k_led_src_sw_foward,
  k_led_normal_stat
} e_led_cmd_src;

typedef enum {
  k_led_random,
  k_led_red,
  k_led_green,
  k_led_light_blue,
  k_led_blue,
  k_led_white,
  k_led_yellow,
  k_led_orange,
  k_led_purple,
  k_led_none
} e_led_color;

typedef struct _led_ctrl_t
{
  /* data */
  uint8_t cmd_update;
  struct {
    bool r;
    bool g;
    bool b;
  } basic_color;
#if USE_BRIGHTNESS
  uint8_t light;
#else
  struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
  }light;
#endif
} led_ctrl_t;

typedef struct {
  uint8_t r;
  uint8_t g;
  uint8_t b;
}led_ctrl_rslt_t;

void led_cmd_update();
uint8_t set_led_cmd(e_led_cmd_src cmd);

void setLed_Rainbow(uint8_t id, uint8_t hue, uint8_t brightness);
//void setLed_HSV(int id, int H, int S, int V);
void setLed_RGB(int id, int R, int G, int B);
void Set_LED (int LEDnum, led_ctrl_rslt_t rslt);
void close_LED (int LEDnum);
void Set_Brightness (int brightness);
void WS2812_Send (void);

#ifdef __cplusplus
}
#endif
#endif /*__LED_WS2812_H__ */