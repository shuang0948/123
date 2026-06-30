#include "ir_proximity.h"
#include "../Src/lib/FLASH_PAGE_F1.h"
#include "cmsis_os.h"

#define IR_NUM 4
#define IR_ADC_RESOLUTION 4096
#define IR_ADC_VREF 3.3
#define IR_SENSITIVITY_CNT 5
#define IR_SAMPLE_CNT 10
#define IR_DEFALT_THOLD 700 //200改150
extern ADC_HandleTypeDef hadc1;

osSemaphoreId_t ir_calib_mutex_id = NULL;
uint32_t ir_data[IR_NUM];

static uint32_t ir_threshold[IR_NUM] = {IR_DEFALT_THOLD,IR_DEFALT_THOLD,IR_DEFALT_THOLD,IR_DEFALT_THOLD};
static uint8_t IR_is_trigg[k_ir_all] = {0};

void IR_Init() {
  ir_calib_mutex_id = osSemaphoreNew(3U, 3U, NULL);
  HAL_ADCEx_Calibration_Start(&hadc1,ADC_SINGLE_ENDED);
  HAL_ADC_Start_DMA(&hadc1, ir_data, IR_NUM);
  ir_thold_init();
}

uint16_t IR_GetIR_DATA(e_ir_sensor_t ir_dir) {
    if (ir_dir >= k_ir_all) return 0;
    return ir_data[ir_dir];
}

void IR_GetIR_Voltage(float *vol_r, float *vol_c, float *vol_l)
{
    *vol_r = (ir_data[0] / (float)IR_ADC_RESOLUTION)*IR_ADC_VREF;
    *vol_c = (ir_data[2] / (float)IR_ADC_RESOLUTION)*IR_ADC_VREF;
    *vol_l = (ir_data[1] / (float)IR_ADC_RESOLUTION)*IR_ADC_VREF;
}

e_ir_calib_stat_t ir_calib_stat = k_ir_calib_idle;

e_ir_calib_stat_t ir_get_calib_stat (void) {
  return ir_calib_stat;
}

void IR_calibration_process(e_ir_sensor_t ir_calib_dir) {
  
  if (ir_calib_mutex_id == NULL) return;
  if (osSemaphoreAcquire(ir_calib_mutex_id,0) != osOK) return;
  ir_calib_stat = k_ir_calib_processing;
  uint32_t m_ir_sum[3] = {0};
  uint16_t sample_cnt = 0;
  
  
  while(++sample_cnt <= 1000) {
    m_ir_sum[k_ir_front] += IR_GetIR_DATA(k_ir_front);
    m_ir_sum[k_ir_right] += IR_GetIR_DATA(k_ir_right);
    m_ir_sum[k_ir_left] += IR_GetIR_DATA(k_ir_left);
    osDelay(1);
  }
  switch (ir_calib_dir)
    {
    case k_ir_front: 
      ir_threshold[k_ir_front] = m_ir_sum[k_ir_front]/sample_cnt;
      eeprom_write_data(&ir_threshold[k_ir_front],k_eeprom_id_ir_f);
      break;
    case k_ir_right: 
      ir_threshold[k_ir_right] = m_ir_sum[k_ir_right]/sample_cnt;
      eeprom_write_data(&ir_threshold[k_ir_right],k_eeprom_id_ir_r);
      break;
    case k_ir_left:  
      ir_threshold[k_ir_left] = m_ir_sum[k_ir_left]/sample_cnt;
      eeprom_write_data(&ir_threshold[k_ir_left],k_eeprom_id_ir_l);
      break;
    case k_ir_all:
      ir_threshold[k_ir_front] = m_ir_sum[k_ir_front]/sample_cnt;
      ir_threshold[k_ir_right] = m_ir_sum[k_ir_right]/sample_cnt;
      ir_threshold[k_ir_left] = m_ir_sum[k_ir_left]/sample_cnt;
      eeprom_write_data(&ir_threshold[k_ir_front],k_eeprom_id_ir_f);
      eeprom_write_data(&ir_threshold[k_ir_right],k_eeprom_id_ir_r);
      eeprom_write_data(&ir_threshold[k_ir_left],k_eeprom_id_ir_l);
      break;
    }
  osSemaphoreRelease(ir_calib_mutex_id);
  
  ir_calib_stat = k_ir_calib_idle;
}

void ir_thold_init() {
  if (ir_calib_mutex_id == NULL) return;
  eeprom_read_data(&ir_threshold[k_ir_front],k_eeprom_id_ir_f);
  eeprom_read_data(&ir_threshold[k_ir_right],k_eeprom_id_ir_r);
  eeprom_read_data(&ir_threshold[k_ir_left],k_eeprom_id_ir_l);

  /*check ir_thold*/
  for (uint8_t i = 0; i < k_ir_all; i ++) {
    ir_threshold[i] = (ir_threshold[i] > IR_ADC_RESOLUTION) ? IR_DEFALT_THOLD : ir_threshold[i];
  }
}

uint16_t get_IR_thold(e_ir_sensor_t ir_dir) {
  if (ir_dir >= k_ir_all) return 0;
  return ir_threshold[ir_dir];
}

uint8_t get_ir_trigg_stat (e_ir_sensor_t ir_idx) {
  return IR_is_trigg[ir_idx];
}


static uint8_t m_ir_sample_cnt = 0;
static uint8_t m_ir_trig_cnt[k_ir_all] = {0};

void Read_IR() {
  
  uint16_t WALL_THRESHOLD = 0;

  for (uint8_t ir_idx = k_ir_right; ir_idx < k_ir_all; ir_idx++) {
    
    WALL_THRESHOLD = get_IR_thold(ir_idx);

    m_ir_trig_cnt[ir_idx] += IR_GetIR_DATA(ir_idx) >= get_IR_thold(ir_idx) ? 1 : 0;
  }

  if (++m_ir_sample_cnt > IR_SAMPLE_CNT) {
    for (uint8_t ir_idx = k_ir_right; ir_idx < k_ir_all; ir_idx++) {
      
      IR_is_trigg[ir_idx] = (m_ir_trig_cnt[ir_idx] > IR_SENSITIVITY_CNT) ? 1 : 0;
      m_ir_trig_cnt[ir_idx] = 0;
    }
    m_ir_sample_cnt = 0;
  }
  
}