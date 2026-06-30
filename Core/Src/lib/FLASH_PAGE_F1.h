
/**
  ***************************************************************************************************************
  ***************************************************************************************************************
  ***************************************************************************************************************
  File:	      FLASH_PAGE_F1.h
  Modifier:   ControllersTech.com
  Updated:    27th MAY 2021
  ***************************************************************************************************************
  Copyright (C) 2017 ControllersTech.com
  This is a free software under the GNU license, you can redistribute it and/or modify it under the terms
  of the GNU General Public License version 3 as published by the Free Software Foundation.
  This software library is shared with public for educational purposes, without WARRANTY and Author is not liable for any damages caused directly
  or indirectly by this software, read more about this on the GNU General Public License.
  ***************************************************************************************************************
*/

#ifndef INC_FLASH_PAGE_F1_H_
#define INC_FLASH_PAGE_F1_H_

#include "stm32f3xx_hal.h"

/*sensor parameter only be stored in last page (0x0801FC00 ~ 0x0801FFFF)*/
#define EEPROM_DATA_START_ADDR (0x0801FD00) 
#define EEPROME_EMPTY_DATA (0xFFFFFFFF)

typedef enum {
  /*USER setting*/
  k_eeprom_id_ir_r,
  k_eeprom_id_ir_l,
  k_eeprom_id_ir_f,
  k_eeprom_id_lora_addr,
  k_eeprom_id_lora_ch,
  /*System auto generate*/
  k_eeprom_id_motion_mode,
  k_eeprom_id_pogo_chrg_rest_flag,
  k_eeprom_id_gm_move_times,
  k_eeprom_id_num
} e_eeprom_data_id_t;

uint32_t Flash_Write_Data (uint32_t StartPageAddress, uint32_t *Data, uint16_t numberofwords);

void Flash_Read_Data (uint32_t StartPageAddress, uint32_t *RxBuf, uint16_t numberofwords);

void Convert_To_Str (uint32_t *Data, char *Buf);

void Flash_Write_NUM (uint32_t StartSectorAddress, float Num);

float Flash_Read_NUM (uint32_t StartSectorAddress);

void eeprom_write_data (uint32_t *RxBuf, e_eeprom_data_id_t data_id);
void eeprom_read_data (uint32_t *RxBuf, e_eeprom_data_id_t data_id);

/********************  FLASH_Error_Codes   ***********************//*
HAL_FLASH_ERROR_NONE      0x00U  // No error
HAL_FLASH_ERROR_PROG      0x01U  // Programming error
HAL_FLASH_ERROR_WRP       0x02U  // Write protection error
HAL_FLASH_ERROR_OPTV      0x04U  // Option validity error
*/


#endif /* INC_FLASH_PAGE_F1_H_ */
