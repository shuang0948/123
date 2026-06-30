#include "led_ws2812.h"
#include "tim.h"

uint8_t LED_Data[MAX_LED][4];
uint8_t LED_Mod[MAX_LED][4];  // for brightness

int data_sent_flag = 0;


//it RGB curve can find here: bit.ly/3QOaSQd
void setLed_Rainbow(uint8_t id, uint8_t hue, uint8_t brightness){
	
	hue = hue % 256;
	
	uint8_t R = 0;
	uint8_t G = 0;
	uint8_t B = 0;

	if(hue>= 0 && hue < 32){
		R = (hue * (-95.0 / 32.0)) + 255.0;
	}else if(hue >= 32 && hue < 64){
		R = 160;
	}else if(hue >= 64 && hue < 96){
		R = (hue * (-160.0 / 32.0)) + 480.0;
	}else if(hue >= 96 && hue < 160){
		R = 0;
	}else if(hue >= 160 && hue <= 255){
		R = (hue * (255.0 / 96.0)) - 425;
	}


	if(hue >= 0 && hue < 96){
		G = (hue * (255.0 / 96.0));
	}else if(hue >= 96 && hue < 128){
		G = (hue * (-95.0 / 32)) + 540.0;
	}else if(hue >= 128 && hue < 160){
		G = (hue * (-160.0 / 32)) + 800.0;
	}else if(hue >= 160 && hue <= 255){
		G = 0;
	}

	if(hue >= 0 && hue < 96){
		B = 0;
	}else if(hue >= 96 && hue < 128){
		B = (hue * (85.0 / 32.0)) - 255.0;
	}else if(hue >= 128 && hue < 160){
		B = (hue * (170.0 / 32.0)) - 595.0;
	}else if(hue >= 160 && hue <= 255){
		B = (hue * (-255.0 / 96.0)) + 680.0;
	}

	LED_Data[id][0] = id;
	LED_Data[id][1] = G * (brightness / 255.0);
	LED_Data[id][2] = R * (brightness / 255.0);
	LED_Data[id][3] = B * (brightness / 255.0);
}

//not really accurate so we can just abandom it
/*void setLed_HSV(int id, int H, int S, int V){
	float c = (V / 100.0) * (S / 100.0);
	float x = c * (1.0 - fabs(fmod((H / 60.0), 2.0) - 1.0));
	float m = (V / 100.0) - c;

	float r = 0;
	float g = 0;
	float b = 0;

	if(H >= 0 && H < 60){
		r = c;
		g = x;
		b = 0;
	}else if(H >= 60 && H < 120){
		r = x;
		g = c;
		b = 0;
	}else if(H >= 120 && H < 180){
		r = 0;
		g = c;
		b = x;
	}else if(H >= 180 && H < 240){
		r = 0;
		g = x;
		b = c;
	}else if(H >= 240 && H < 300){
		r = x;
		g = 0;
		b = c;
	}else if(H >= 300 && H < 360){
		r = c;
		g = 0;
		b = x;
	}

	int R = (r + m) * 255;
	int G = (g + m) * 255;
	int B = (b + m) * 255;

	LED_Data[id][0] = id;
	LED_Data[id][1] = G;
	LED_Data[id][2] = R;
	LED_Data[id][3] = B;
}
*/

void setLed_RGB(int id, int R, int G, int B){
	LED_Data[id][0] = id;
	LED_Data[id][1] = G;
	LED_Data[id][2] = R;
	LED_Data[id][3] = B;
}

void Set_LED (int LEDnum, led_ctrl_rslt_t rslt)
{
	LED_Data[LEDnum][0] = LEDnum;
	LED_Data[LEDnum][1] = rslt.g;
	LED_Data[LEDnum][2] = rslt.r;
	LED_Data[LEDnum][3] = rslt.b;
}
void close_LED (int LEDnum) {
  LED_Data[LEDnum][0] = LEDnum;
	LED_Data[LEDnum][1] = 0;
	LED_Data[LEDnum][2] = 0;
	LED_Data[LEDnum][3] = 0;
}

void Set_Brightness (int brightness)  // 0-45
{
#if USE_BRIGHTNESS

	if (brightness > 45) brightness = 45;
	for (int i=0; i<MAX_LED; i++)
	{
		LED_Mod[i][0] = LED_Data[i][0];
		for (int j=1; j<4; j++)
		{
			float angle = 90-brightness;  // in degrees
			angle = angle*PI / 180;  // in rad
			LED_Mod[i][j] = (LED_Data[i][j])/(tan(angle));
		}
	}

#endif

}

uint16_t pwmData[(24*MAX_LED)+50];

void WS2812_Send (void)
{
	uint32_t indx=0;
	uint32_t color;


	for (int i= 0; i<MAX_LED; i++)
	{
#if USE_BRIGHTNESS
		color = ((LED_Mod[i][1]<<16) | (LED_Mod[i][2]<<8) | (LED_Mod[i][3]));
#else
		color = ((LED_Data[i][1]<<16) | (LED_Data[i][2]<<8) | (LED_Data[i][3]));
#endif

		for (int i=23; i>=0; i--)
		{
			if (color&(1<<i))
			{
				pwmData[indx] = 18;  // 2/3 of 90
			}

			else pwmData[indx] = 4;  // 1/3 of 90

			indx++;
		}

	}

	for (int i=0; i<50; i++)
	{
		pwmData[indx] = 0;
		indx++;
	}
	
	HAL_TIM_PWM_Start_DMA(&htim3, TIM_CHANNEL_1, (uint32_t *)pwmData, (uint16_t)indx);
	while (!data_sent_flag){};
	data_sent_flag = 0;
}

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
	HAL_TIM_PWM_Stop_DMA(&htim3, TIM_CHANNEL_1);
	data_sent_flag=1;
}

e_led_cmd_src cur_led_cmd = k_led_src_sw_back;

uint8_t set_led_cmd(e_led_cmd_src cmd) {  
  uint8_t cmd_update = 0;
  if (cur_led_cmd != cmd) {
    cmd_update = 1;
    cur_led_cmd = cmd;
  }
  return cmd_update;
}

