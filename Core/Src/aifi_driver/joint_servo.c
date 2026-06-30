#include "../Inc/aifi_inc/aifi_config.h"
#include "joint_servo.h"
#include "usart.h"
#include "../Inc/fsm.h"
#include "../Inc/motion_engine.h"
#include <string.h>
#include <stdbool.h>
#include "safety.h"
#include <stdlib.h>
#include "cmsis_os.h"
#include <math.h>
#include "semphr.h"
#include "FreeRTOS.h"

#define SZ_1Byte (1)
#define SZ_2Byte (2)
#define SZ_4Byte (4)
#define ARRIVAL_THRESHOLD 40
// extern UART_HandleTypeDef huart4;
uint8_t dma_buffer_[32];  
uint8_t JS_err_code[2] = {0};
extern SemaphoreHandle_t uart4_tx_sem;
extern SemaphoreHandle_t uart4_rx_sem;
const uint8_t ctrl_table_addr[CTRL_IDX_NUM] = {
    /* R/W */
    [CTRL_IDX_TORQUE_EN]     = 0x28, //Motor Torque On/Off
    [CTRL_IDX_GOAL_POS]      = 0x2A, //Target Position
    [CTRL_IDX_GOAL_VELOCITY]    = 0x2E,
    [CTRL_IDX_PROFILE_VELOCITY] = 0x2E,     // Target Velocity(speed mode)
    [CTRL_IDX_OPERATING_MODE]    = 0x21,
    [CTRL_IDX_BAUD_RATE]    = 0x06,
    [CTRL_IDX_LOCK_FLAG]    = 0x37,
    [CTRL_IDX_ID]           = 0x05,
    [CTRL_IDX_MIN_ANGLE_LIMIT] = 0x09,
    [CTRL_IDX_MAX_ANGLE_LIMIT] = 0x0B, //Multi-turn Absolute Position Control Set 0
    [CTRL_IDX_PHASE]        = 0x12,
    /* Read only */
    [CTRL_IDX_PRESENT_POS]   = 0x38, //Present Position
    [CTRL_IDX_PRESENT_SPD]   = 0x3A, //Present Speed
    [CTRL_IDX_PRESENT_CURR]  = 0x3C, 
    [CTRL_IDX_PRESENT_VOLT]  = 0x3E, 
    [CTRL_IDX_PRESENT_TEMP]  = 0x3F,
    [CTRL_IDX_MOVING_FLAG]  = 0x42,
};

const uint8_t ctrl_data_size[CTRL_IDX_NUM] = {
    [CTRL_IDX_TORQUE_EN]    = SZ_1Byte,
    [CTRL_IDX_GOAL_POS]     = SZ_2Byte,
    [CTRL_IDX_GOAL_VELOCITY]   = SZ_2Byte,
    [CTRL_IDX_PROFILE_VELOCITY] = SZ_2Byte,
    [CTRL_IDX_OPERATING_MODE]   = SZ_1Byte,
    [CTRL_IDX_BAUD_RATE]    = SZ_1Byte,
    [CTRL_IDX_LOCK_FLAG]    = SZ_1Byte,
    [CTRL_IDX_ID]           = SZ_1Byte,
    [CTRL_IDX_MIN_ANGLE_LIMIT] = SZ_2Byte,
    [CTRL_IDX_MAX_ANGLE_LIMIT] = SZ_2Byte,
    [CTRL_IDX_PHASE]        = SZ_1Byte,

    [CTRL_IDX_PRESENT_POS]  = SZ_2Byte,
    [CTRL_IDX_PRESENT_SPD]  = SZ_2Byte,
    [CTRL_IDX_PRESENT_CURR] = SZ_2Byte,
    [CTRL_IDX_PRESENT_VOLT] = SZ_1Byte,
    [CTRL_IDX_PRESENT_TEMP] = SZ_1Byte,
    [CTRL_IDX_MOVING_FLAG] = SZ_1Byte,
};

void JS_Speed_Move(const uint8_t id, const int16_t speed) {
    char Speed_H1, Speed_L;//H~L:H1~H3~L
    Speed_H1 = (speed >> 8) & 0xFF;
    //Speed_H2 = (speed >> 16) & 0xFF;
    //Speed_H3 = (speed >> 8) & 0xFF;
    Speed_L = speed & 0xFF;
    int8_t data[3];
    data[0] = ctrl_table_addr[CTRL_IDX_GOAL_VELOCITY];
    data[1] = Speed_L;
    //data[2] = Speed_H3;
    //data[3] = Speed_H2;
    data[2] = Speed_H1;
    JS_HalfDuplex_Send_Data(id, (enum js_inst)WRITE, 3, data);
}

uint16_t Convert_To_STS_Format(int16_t val) { //處理寫入第15bit正負號
    if (val >= 0) {
        return (uint16_t)val;
    } else {
        // 如果是負數：取絕對值，然後把第 15 bit 設為 1
        return (uint16_t)(-val) | 0x8000;
    }
}

void JS_Move_Speed_to_Pos(const uint8_t id, const int16_t pos, const uint16_t speed) {
    uint8_t speed_data[2];

    speed_data[0] = (uint8_t)(speed & 0xFF);
    speed_data[1] = (uint8_t)((speed >> 8) & 0xFF);
    
    uint8_t tx_spd[3];
    tx_spd[0] = ctrl_table_addr[CTRL_IDX_PROFILE_VELOCITY]; 
    tx_spd[1] = speed_data[0];
    tx_spd[2] = speed_data[1];
    JS_HalfDuplex_Send_Data(id, (enum js_inst)WRITE, 3, tx_spd);
    osDelay(2); 

    uint8_t pos_data[2];
    uint16_t sts_pos = Convert_To_STS_Format(pos); // 處理bit15正負號
    
    pos_data[0] = (uint8_t)(sts_pos & 0xFF);         
    pos_data[1] = (uint8_t)((sts_pos >> 8) & 0xFF);
    uint8_t tx_pos[3]; 
    tx_pos[0] = ctrl_table_addr[CTRL_IDX_GOAL_POS];
    tx_pos[1] = pos_data[0];
    tx_pos[2] = pos_data[1];
    JS_HalfDuplex_Send_Data(id, (enum js_inst)WRITE, 3, tx_pos);
}

void SYNC_Move_Speed_to_Pos(const int16_t pos[2], const uint16_t speed[2]) {
    // SYN_WRITE 同時寫入兩個馬達的位置+時間+速度 (連續6 bytes從0x2A開始)
    // 0x2A-0x2B: Goal Position, 0x2C-0x2D: Goal Time(設0), 0x2E-0x2F: Goal Speed
    
    uint16_t sts_pos1 = Convert_To_STS_Format(pos[0]);
    uint16_t sts_pos2 = Convert_To_STS_Format(pos[1]);
    
    uint8_t data[16];
    data[0] = ctrl_table_addr[CTRL_IDX_GOAL_POS];  // 0x2A 起始地址
    data[1] = 6;  // 每個馬達寫入 6 bytes
    
    // 馬達1 (ID=1): Position + Time + Speed
    data[2]  = 1;
    data[3]  = (uint8_t)(sts_pos1 & 0xFF);
    data[4]  = (uint8_t)((sts_pos1 >> 8) & 0xFF);
    data[5]  = 0;  // Time L
    data[6]  = 0;  // Time H
    data[7]  = (uint8_t)(speed[0] & 0xFF);
    data[8]  = (uint8_t)((speed[0] >> 8) & 0xFF);
    
    // 馬達2 (ID=2): Position + Time + Speed
    data[9]  = 2;
    data[10] = (uint8_t)(sts_pos2 & 0xFF);
    data[11] = (uint8_t)((sts_pos2 >> 8) & 0xFF);
    data[12] = 0;  // Time L
    data[13] = 0;  // Time H
    data[14] = (uint8_t)(speed[1] & 0xFF);
    data[15] = (uint8_t)((speed[1] >> 8) & 0xFF);
    
    JS_HalfDuplex_Send_Data(0xFE, SYN_WRITE, 6, data);
}

void JS_Move_Position(const uint8_t id, const uint16_t pos) {
    uint8_t data[3];
    data[0] = ctrl_table_addr[CTRL_IDX_GOAL_POS];
    data[1] = pos & 0xff;
    data[2] = (pos >> 8);
    JS_HalfDuplex_Send_Data(id, (enum js_inst)WRITE, 3, data);
}

void JS_Torque_EN(const uint8_t id, const uint16_t en) {
    uint8_t data[2];
    data[0] = ctrl_table_addr[CTRL_IDX_TORQUE_EN];
    data[1] = en;
    JS_HalfDuplex_Send_Data(id, (enum js_inst)WRITE, 2, data);
}

void JS_Init() {
    JS_Power_Off();
}

void JS_Power_On() {
    HAL_GPIO_WritePin(JOINT_MOTOR_PWR_EN_GPIO_Port, JOINT_MOTOR_PWR_EN_Pin, GPIO_PIN_SET);
    osDelay(500);//wait servo ready
    JS_Torque_EN(1,1);
    JS_Torque_EN(2,1);
}

void JS_Power_Off() {
  JS_Torque_EN(1,0);
  JS_Torque_EN(2,0);
  HAL_GPIO_WritePin(JOINT_MOTOR_PWR_EN_GPIO_Port, JOINT_MOTOR_PWR_EN_Pin, GPIO_PIN_RESET);
}

int check_servo_limit_pos(uint8_t id,uint16_t pos) {
  uint8_t success = 1;
  switch (id)
  {
  case 1:
    if (pos >= ID1_LIMIT_POS_MAX && pos <= ID1_LIMIT_POS_MIN)
      success = -1;
    break;
  case 2:
    if (pos >= ID2_LIMIT_POS_MAX && pos <= ID2_LIMIT_POS_MIN)
      success = -1;
    break;
  default:
    success = -1;
    break;
  }
  return success;
}

uint8_t get_inst_len_n(const enum js_inst inst, const uint8_t n) {
    if (inst == WRITE) return (n+0x02);
    if (inst == REG_WRITE) return (n+0x02);
    if (inst == SYN_WRITE) return ((n+1)*JS_NUM_SERVO+0x04);
    if (inst == SYN_READ) return (JS_NUM_SERVO+0x04);
    if (inst == PING) return 0x02;
    if (inst == READ) return 0x04;
    if (inst == ACTION) return 0x02;
    if (inst == FACTORY_RST) return 0x02;
    if (inst == REBOOT) return 0x02;
    return 0x00;
}

void JS_HalfDuplex_Send_Data(const uint8_t id, 
                             const uint8_t inst, 
                             uint8_t para_n, 
                             uint8_t* data){
    if (huart4.gState != HAL_UART_STATE_READY) {
        return;
    }
    uint8_t len = get_inst_len_n(inst, para_n);
    uint8_t checksum = id + len + (uint8_t)inst;
    dma_buffer_[0] = 0xFF;
    dma_buffer_[1] = 0xFF;
    dma_buffer_[2] = id;
    dma_buffer_[3] = len;
    dma_buffer_[4] = inst;
    
    // 計算實際需要複製的資料長度
    int actual_data_len;
    if (inst == SYN_WRITE) {
        // para_n 是每個馬達的資料長度（不含ID）
        // 實際資料 = addr(1) + len(1) + (ID + data) * N
        actual_data_len = 2 + (para_n + 1) * JS_NUM_SERVO;
    } else if(inst == SYN_READ) {
        actual_data_len = 2 + JS_NUM_SERVO;
    } else { 
        actual_data_len = para_n;
    }
    
    int i;
    for (i = 0; i < actual_data_len; i++) {
        dma_buffer_[5+i] = data[i];
        checksum += data[i];
    }
    dma_buffer_[5+i] = ~checksum;
    uint8_t send_len = 6+i;
    
    HAL_GPIO_WritePin(JOINT_MOTOR_TX_EN_GPIO_Port, JOINT_MOTOR_TX_EN_Pin, GPIO_PIN_SET);
    HAL_HalfDuplex_EnableTransmitter(&huart4);  // 切換到發送模式
    // 啟動 DMA 傳輸
    if (HAL_UART_Transmit_DMA(&huart4, dma_buffer_, send_len) != HAL_OK) {
        // 錯誤處理
        HAL_GPIO_WritePin(JOINT_MOTOR_TX_EN_GPIO_Port, JOINT_MOTOR_TX_EN_Pin, GPIO_PIN_RESET);
        return;
    }
    //    檢查號誌是否存在且排程器是否運行中 (避免在初始化階段 Crash)
    if (uart4_tx_sem != NULL && osKernelGetState() == osKernelRunning) {
        //    等待號誌，而不是忙碌等待。可以設定一個超時時間 (例如 100ms)
        //    這會讓任務進入 Blocked 狀態，CPU 會立刻去執行其他任務
        if (xSemaphoreTake(uart4_tx_sem, pdMS_TO_TICKS(100)) == pdTRUE) {
            // 如果成功收到了號誌，代表 DMA 傳輸完成
            while(__HAL_UART_GET_FLAG(&huart4, UART_FLAG_TC) == RESET);
            HAL_GPIO_WritePin(JOINT_MOTOR_TX_EN_GPIO_Port, JOINT_MOTOR_TX_EN_Pin, GPIO_PIN_RESET);
        } else {
            // 如果超時，代表 DMA 傳輸在預期時間內沒有完成，需要處理錯誤
            HAL_UART_AbortTransmit(&huart4);
            HAL_GPIO_WritePin(JOINT_MOTOR_TX_EN_GPIO_Port, JOINT_MOTOR_TX_EN_Pin, GPIO_PIN_RESET);
        }
    } else {
        // 初始化階段或號誌未建立時的 Fallback (Busy Wait)
        // 確保 JS_Init() 在 main() 中呼叫時不會因為號誌未建立而當機
        while(__HAL_UART_GET_FLAG(&huart4, UART_FLAG_TC) == RESET);

        // 然後立刻禁用發送器
        HAL_GPIO_WritePin(JOINT_MOTOR_TX_EN_GPIO_Port, JOINT_MOTOR_TX_EN_Pin, GPIO_PIN_RESET);
    }
}

void JS_Action(const uint8_t id) {
    JS_HalfDuplex_Send_Data(id, (enum js_inst)ACTION, 0, NULL);
}


#define RX_FULL_ERROR_PKG_LEN 7
#define RX_BUF_ERROR_PKG_SIZE 30
static uint8_t js_err_rx_buff[RX_BUF_ERROR_PKG_SIZE] = {0};
static uint8_t lose_pkg_cnt[2] = {0};

void JS_update_err_code() {

  HAL_GPIO_WritePin(JOINT_MOTOR_TX_EN_GPIO_Port, JOINT_MOTOR_TX_EN_Pin, GPIO_PIN_RESET);
  HAL_HalfDuplex_EnableReceiver(&huart4);
  if (HAL_UART_Receive(&huart4, js_err_rx_buff, RX_BUF_ERROR_PKG_SIZE, 10) != HAL_OK) {
    __HAL_UART_CLEAR_OREFLAG(&huart4);
  }
  
  //parser pakage(recieve) to get error code
  uint8_t i = 0;
  uint8_t rx_succ[2] = {0};

  uint8_t id = 1;
  uint8_t checksum = 0xFF;
  uint8_t err_code = 0;  

  while (RX_BUF_ERROR_PKG_SIZE-i >= RX_FULL_ERROR_PKG_LEN) {
    if (js_err_rx_buff[i] == 0xFF && js_err_rx_buff[i+1] == 0xFF && js_err_rx_buff[i+2] == id) {
      err_code = js_err_rx_buff[i+4];
      checksum = ~(id + js_err_rx_buff[i+3] + js_err_rx_buff[i+4]);//id + len + error
      break; // get header
    }
    i++;
  }

  if (checksum == js_err_rx_buff[i+5]) {
    rx_succ[0] = 1;
    JS_err_code[0] = err_code;
  }

  i = 0;
  id = 2;
  checksum = 0xFF;
  err_code = 0;

  while (RX_BUF_ERROR_PKG_SIZE-i >= RX_FULL_ERROR_PKG_LEN) {
    if (js_err_rx_buff[i] == 0xFF && js_err_rx_buff[i+1] == 0xFF && js_err_rx_buff[i+2] == id) {
      err_code = js_err_rx_buff[i+4];
      checksum = ~(id + js_err_rx_buff[i+3] + js_err_rx_buff[i+4]);//id + len + error
      break; // get header
    }
    i++;
  }

  if (checksum == js_err_rx_buff[i+5]) {
    rx_succ[1] = 1;
    JS_err_code[1] = err_code;
  }

  if (rx_succ[0] == 0) {
    lose_pkg_cnt[0]++;
  } else {
    lose_pkg_cnt[0] = 0;
  }

  if (rx_succ[1] == 0) {
    lose_pkg_cnt[1]++;
  } else{
    lose_pkg_cnt[1] = 0;
  }

  if (lose_pkg_cnt[0] > 20 && lose_pkg_cnt[1] > 20) {
    fsm_set_error_code(k_ERROR_JS_BOTH_DISCONNECT);
  } else if (lose_pkg_cnt[1] > 20) {
    fsm_set_error_code(k_ERROR_JS_ID2_DISCONNECT);
  } else if (lose_pkg_cnt[0] > 20) {
    fsm_set_error_code(k_ERROR_JS_ID1_DISCONNECT);
  }

  memset(js_err_rx_buff,0,sizeof(js_err_rx_buff));
}

int JS_Read_Value(uint8_t js_id, uint8_t ctrl_idx, uint8_t* out_buf) {
  uint8_t data_len = ctrl_data_size[ctrl_idx];
  uint8_t rx_len = 6 + data_len;
  uint8_t rx_dma_buf[16] = {0}; // 4 bytes data時，16夠用
  uint8_t checksum = 0xFF;
  uint8_t params[2];

  params[0] = ctrl_table_addr[ctrl_idx];
  params[1] = data_len;
  JS_HalfDuplex_Send_Data(js_id, (enum js_inst)READ, 2, params);

  HAL_HalfDuplex_EnableReceiver(&huart4);
  HAL_StatusTypeDef rx_result = HAL_ERROR;
  if(uart4_rx_sem != NULL && osKernelGetState() == osKernelRunning) {
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    if (HAL_UART_Receive_DMA(&huart4, rx_dma_buf, rx_len) == HAL_OK) {
      // DMA 啟動成功，等待接收完成信號量
      if(xSemaphoreTake(uart4_rx_sem, pdMS_TO_TICKS(50)) == pdTRUE) {
        rx_result = HAL_OK;
      } else {
        // 超時，中止接收
        HAL_UART_AbortReceive(&huart4);
      }
    }
    // 如果 DMA 啟動失敗，rx_result 保持 HAL_ERROR
  } else {
    rx_result = HAL_UART_Receive(&huart4, rx_dma_buf, rx_len, 50);
  }
  if(rx_result != HAL_OK){
    return -1;
  }

  // 檢查 header
  if (rx_dma_buf[0] == 0xFF && rx_dma_buf[1] == 0xFF && rx_dma_buf[2] == js_id) {
    // 計算校驗碼
    checksum = js_id + rx_dma_buf[3] + rx_dma_buf[4];
    for (uint8_t j = 0; j < data_len; j++) {
      checksum += rx_dma_buf[5+j];
    }
    checksum = ~checksum;
    if (checksum == rx_dma_buf[5+data_len]) {
      for (uint8_t j = 0; j < data_len; j++) {
        out_buf[j] = rx_dma_buf[5+j];
      }
      return 0;
    }
  }
  return -1;
} 

// SYNC_READ: 同時讀取兩個馬達的數值
// out_buf 需要足夠大小存放兩個馬達的資料 (data_len * 2)
// 返回值: 0=兩個都成功, 1=只有ID1成功, 2=只有ID2成功, -1=都失敗
int SYNC_Read_Value(uint8_t ctrl_idx, uint8_t* out_buf) {
  uint8_t data_len = ctrl_data_size[ctrl_idx];
  uint8_t single_pkt_len = 6 + data_len;  // 單一回應封包長度
  uint8_t rx_len = single_pkt_len * 2;    // 兩個馬達的回應
  uint8_t rx_dma_buf[32] = {0};
  uint8_t params[4];

  params[0] = ctrl_table_addr[ctrl_idx];
  params[1] = data_len;
  params[2] = 0x01;  // ID1
  params[3] = 0x02;  // ID2
  JS_HalfDuplex_Send_Data(0xFE, (enum js_inst)SYN_READ, data_len, params);

  HAL_HalfDuplex_EnableReceiver(&huart4);
  HAL_StatusTypeDef rx_result = HAL_ERROR;
  if(uart4_rx_sem != NULL && osKernelGetState() == osKernelRunning) {
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    if (HAL_UART_Receive_DMA(&huart4, rx_dma_buf, rx_len) == HAL_OK) {
      if(xSemaphoreTake(uart4_rx_sem, pdMS_TO_TICKS(100)) == pdTRUE) {
        rx_result = HAL_OK;
      } else {
        HAL_UART_AbortReceive(&huart4);
      }
    }
  } else {
    rx_result = HAL_UART_Receive(&huart4, rx_dma_buf, rx_len, 100);
  }
  if(rx_result != HAL_OK){
    return -1;
  }

  int result = -1;
  uint8_t success_cnt = 0;
  
  // 解析兩個馬達的回應封包
  for (uint8_t motor_idx = 0; motor_idx < 2; motor_idx++) {
    uint8_t target_id = motor_idx + 1;  // ID1 或 ID2
    
    // 搜尋封包 header
    for (uint8_t i = 0; i <= rx_len - single_pkt_len; i++) {
      if (rx_dma_buf[i] == 0xFF && rx_dma_buf[i+1] == 0xFF && rx_dma_buf[i+2] == target_id) {
        // 計算校驗碼
        uint8_t checksum = target_id + rx_dma_buf[i+3] + rx_dma_buf[i+4];
        for (uint8_t j = 0; j < data_len; j++) {
          checksum += rx_dma_buf[i+5+j];
        }
        checksum = ~checksum;
        
        if (checksum == rx_dma_buf[i+5+data_len]) {
          // 校驗成功，複製資料到 out_buf
          for (uint8_t j = 0; j < data_len; j++) {
            out_buf[motor_idx * data_len + j] = rx_dma_buf[i+5+j];
          }
          success_cnt++;
          if (motor_idx == 0) result = 1;       // ID1 成功
          else if (result == 1) result = 0;     // 兩個都成功
          else result = 2;                       // 只有 ID2 成功
        }
        break;  // 找到目標ID就跳出
      }
    }
  }
  
  return result;
}

int16_t Convert_From_STS_Format(uint16_t rx_val) {//處理讀取第15bit正負號
    if (rx_val & 0x8000) {
        // 如果是 1，代表是負數：去掉第 15 bit，然後加上負號
        return -(int16_t)(rx_val & 0x7FFF);
    } else {
        // 如果是 0，代表正數：直接轉型
        return (int16_t)rx_val;
    }
}

// 單馬達讀取位置 (給現有程式碼使用)
bool Get_Present_Position(uint8_t id, int16_t* out_position) {
  uint8_t pos_data[2] = {0};
  if (JS_Read_Value(id, CTRL_IDX_PRESENT_POS, pos_data) == 0) {
    int16_t pos = (int16_t)(pos_data[0] | (pos_data[1] << 8));
    *out_position = Convert_From_STS_Format(pos);
    return true;
  }
  return false;
}

// 同步讀取兩顆馬達位置 (SYNC_READ)
// *out_position[0] = ID1 位置, *out_position[1] = ID2 位置
// 使用方式: int16_t pos1, pos2; int16_t* arr[2] = {&pos1, &pos2}; SYNC_Get_Present_Position(arr);
bool SYNC_Get_Present_Position(int16_t* out_position[2]) {
  uint8_t pos_data[4] = {0};
  if (SYNC_Read_Value(CTRL_IDX_PRESENT_POS, pos_data) == 0) {
    int16_t pos_ID1 = (int16_t)(pos_data[0] | (pos_data[1] << 8));
    int16_t pos_ID2 = (int16_t)(pos_data[2] | (pos_data[3] << 8));
    *out_position[0] = Convert_From_STS_Format(pos_ID1);
    *out_position[1] = Convert_From_STS_Format(pos_ID2);
    return true;
  }
  return false;
}
#define RX_FULL_TOR_EN_PKG_LEN 7
#define RX_BUF_TOR_EN_PKG_SIZE 20
uint8_t torque_en_stat[2] = {1,1};
uint8_t rx_buf[RX_BUF_TOR_EN_PKG_SIZE] = {0};
void JS_check_torque_en(uint8_t js_id) {
  
  uint8_t i = 0;
  uint8_t tx_buf[8] = {0};
  uint8_t checksum = 0xFF;

  tx_buf[0] = 0xFF;
  tx_buf[1] = 0xFF;
  tx_buf[2] = js_id;
  tx_buf[3] = 4; //length
  tx_buf[4] = READ;
  tx_buf[5] = ctrl_table_addr[CTRL_IDX_TORQUE_EN];
  tx_buf[6] = ctrl_data_size[CTRL_IDX_TORQUE_EN];
  tx_buf[7] = 0;
  for (i = 2; i < 7; i++) {
    tx_buf[7] += tx_buf[i];
  }
  tx_buf[7] = ~(tx_buf[7]);

  HAL_GPIO_WritePin(JOINT_MOTOR_TX_EN_GPIO_Port, JOINT_MOTOR_TX_EN_Pin, GPIO_PIN_SET);
  HAL_HalfDuplex_EnableTransmitter(&huart4);
  HAL_UART_Transmit(&huart4, tx_buf, sizeof(tx_buf), 10);
  HAL_GPIO_WritePin(JOINT_MOTOR_TX_EN_GPIO_Port, JOINT_MOTOR_TX_EN_Pin, GPIO_PIN_RESET);
  HAL_HalfDuplex_EnableReceiver(&huart4);
  uint8_t uart_result = HAL_UART_Receive(&huart4, rx_buf, RX_BUF_TOR_EN_PKG_SIZE, 10);
  if (uart_result != HAL_OK) {
    __HAL_UART_CLEAR_OREFLAG(&huart4);
  }

  i = 0;
  while (RX_BUF_TOR_EN_PKG_SIZE-i >= RX_FULL_TOR_EN_PKG_LEN) {
    if (rx_buf[i] == 0xFF && rx_buf[i+1] == 0xFF && rx_buf[i+2] == js_id) {
      checksum = ~(js_id + rx_buf[i+3] + rx_buf[i+4] + rx_buf[i+5]);//id + len + inst + para1(tor_en0)
      break; // get header
    }
    i++;
  }

  if (checksum == rx_buf[i+6]) {
    torque_en_stat[js_id-1] = rx_buf[i+5];
  }
  memset(rx_buf,0,sizeof(rx_buf));
}

// void JS_factory_test_motion () {
// JS_Move_Speed_to_Pos(1, ID1_LIMIT_POS_MAX, 100);
// JS_Move_Speed_to_Pos(2, ID2_LIMIT_POS_MAX, 100);
// osDelay(1500);
// JS_Move_Speed_to_Pos(1, ID1_LIMIT_POS_MIN, 100);
// JS_Move_Speed_to_Pos(2, ID2_LIMIT_POS_MIN, 100);
// JS_update_err_code();
// JS_check_torque_en(1);
// JS_check_torque_en(1);
// JS_check_torque_en(2);
// osDelay(1500);
// }

void JS_check_err_state() {
  
  if (torque_en_stat[0] == 0) {
    JS_Torque_EN(1,1);
    fsm_set_error_code(k_ERROR_JS_ID1_POWER_WIRE_UNSTABLE);
  } else if (torque_en_stat[1] == 0) {
    JS_Torque_EN(2,1);
    fsm_set_error_code(k_ERROR_JS_ID2_POWER_WIRE_UNSTABLE);
  }

  if (JS_err_code[0]) {
    if (JS_err_code[0] & 0x01) {
      fsm_set_error_code(k_ERROR_JS_ID1_INPUT_VOLT);
    } else if (JS_err_code[0] & (0x01<<2)) {
      fsm_set_error_code(k_ERROR_JS_ID1_OVER_HEAT);
    } else if (JS_err_code[0] & (0x01<<3)) {
      fsm_set_error_code(k_ERROR_JS_ID1_ENCODER);
    } else if (JS_err_code[0] & (0x01<<4)) {
      fsm_set_error_code(k_ERROR_JS_ID1_ELEC_SHOCK);
    } else if (JS_err_code[0] & (0x01<<5)) {
      fsm_set_error_code(k_ERROR_JS_ID1_OVERLOAD);
    }
  } else if (JS_err_code[1]) {
    if (JS_err_code[1] & 0x01) {
      fsm_set_error_code(k_ERROR_JS_ID2_INPUT_VOLT);
    } else if (JS_err_code[1] & (0x01<<2)) {
      fsm_set_error_code(k_ERROR_JS_ID2_OVER_HEAT);
    } else if (JS_err_code[1] & (0x01<<3)) {
      fsm_set_error_code(k_ERROR_JS_ID2_ENCODER);
    } else if (JS_err_code[1] & (0x01<<4)) {
      fsm_set_error_code(k_ERROR_JS_ID2_ELEC_SHOCK);
    } else if (JS_err_code[1] & (0x01<<5)) {
      fsm_set_error_code(k_ERROR_JS_ID2_OVERLOAD);
    }
  }
}

void servo_comm_task(void *argument) {
  
  while(1) {
    // if (HAL_UART_Receive()) {

    // }
  }
}

void go_straight(MotionController_t* controller,uint8_t rounds){

    MotorState* p_motor1 = &controller->motor1;
    MotorState* p_motor2 = &controller->motor2;
    uint32_t current_time = get_sys_time_ms();
    static bool first_time = true;
    static uint8_t round_cnt[2] = {0};
    static uint32_t timeout_limit = 0;

    if(first_time){
        controller->motor1 = (MotorState){
          .id = 1,
          .start_time = current_time,
          .state = STATE_SWING_FORWARD,
          .cmd_sent = false,          
          .pos_front = 2048 ,
          .pos_back = 2048 - 450,
          .speed_forward = 11600/2,    
          .speed_back = 11600/4,
          .blind_ratio = 0.85,
        };

        p_motor1->forward_estimated_ms = calc_interval_ms(p_motor1->pos_front, p_motor1->pos_back, p_motor1->speed_forward);
        p_motor1->back_estimated_ms = calc_interval_ms(p_motor1->pos_back, p_motor1->pos_front, p_motor1->speed_back);

        controller->motor2 = (MotorState){
            .id = 2,
            .state = STATE_IDLE,        
            .cmd_sent = false,
            .pos_front = 2048 ,
            .pos_back = 2048 + 450,
            .speed_forward = 11600/2,        
            .speed_back = 11600/4,
            .blind_ratio = 0.85,
        };
        p_motor2->forward_estimated_ms = calc_interval_ms(p_motor2->pos_front, p_motor2->pos_back, p_motor2->speed_forward);
        p_motor2->back_estimated_ms = calc_interval_ms(p_motor2->pos_back, p_motor2->pos_front, p_motor2->speed_back);
        round_cnt[0] = 0;
        round_cnt[1] = 0;
        first_time = false;
    }

    if(p_motor2->state == STATE_IDLE && !first_time) {
        if(p_motor1->state == STATE_SWING_BACK){ //current_time >= p_motor1->start_time + p_motor1->forward_estimated_ms
            p_motor2->state = STATE_SWING_FORWARD;
            p_motor2->cmd_sent = false;
        }
    }

    MotorState* motors[] = {p_motor1, p_motor2};
    for (int i = 0; i < 2; i++) {
        MotorState* m = motors[i];
        uint32_t blind_window = 0;
        int16_t current_pos = 0;

        switch (m->state) {
            case STATE_SWING_FORWARD:
                if (!m->cmd_sent) {
                    JS_Move_Speed_to_Pos(m->id, m->pos_back, m->speed_forward);
                    m->cmd_sent = true;
                    m->last_cmd_time = current_time;
                    timeout_limit = m->forward_estimated_ms * 1.5;
                    if (timeout_limit < 400)  timeout_limit = 400;  //minimum timeout
                }

                if (m->cmd_sent) {
                    blind_window = (uint32_t)(m->forward_estimated_ms * m->blind_ratio);
                    if ((current_time - m->last_cmd_time) < blind_window) {
                        // Do nothing (Let motor run)
                    }
                    else {
                        if (Get_Present_Position(m->id, &current_pos)) {
                            int16_t diff = abs(m->pos_back - current_pos);
                            if (diff < ARRIVAL_THRESHOLD) {
                                m->state = STATE_SWING_BACK;
                                m->cmd_sent = false;
                            }      
                        }
                        if ((current_time - m->last_cmd_time) > timeout_limit) {
                             m->state = STATE_SWING_BACK;
                             m->cmd_sent = false;
                        }
                    }
                }
                break;



            case STATE_SWING_BACK:

                if (!m->cmd_sent) {
                    JS_Move_Speed_to_Pos(m->id, m->pos_front, m->speed_back);
                    m->cmd_sent = true;
                    m->last_cmd_time = current_time;
                    timeout_limit = m->back_estimated_ms * 1.5;
                    if (timeout_limit < 400)  timeout_limit = 400;  //minimum timeout
                }
                if (m->cmd_sent) {
                    blind_window = (uint32_t)(m->back_estimated_ms * m->blind_ratio);
                    if ((current_time - m->last_cmd_time) < blind_window) {
                        // Do nothing (Let motor run)
                    }
                    else{
                        if (Get_Present_Position(m->id, &current_pos)) {
                            int16_t diff = abs(m->pos_front - current_pos);
                            if (diff < ARRIVAL_THRESHOLD) {
                                if(round_cnt[i] > rounds ){
                                    m->state = STATE_IDLE;
                                    m->cmd_sent = false;
                                }else{
                                    m->state = STATE_SWING_FORWARD;
                                    m->cmd_sent = false;                                
                                }
                                round_cnt[i]++;
                            }else if ((current_time - m->last_cmd_time) > timeout_limit) {
                            if(round_cnt[i] > rounds ){
                                m->state = STATE_IDLE;
                                m->cmd_sent = false;                               
                                
                            }else {
                                m->state = STATE_SWING_FORWARD;
                                m->cmd_sent = false;
                            }
                            round_cnt[i]++;
                            }   
                        }
                    }
                }
                break;
            case STATE_IDLE:
                break;
        }
    }
    if(p_motor1->state == STATE_IDLE && p_motor2->state == STATE_IDLE && !first_time){
        first_time = true;
        round_cnt[0] = 0;
        round_cnt[1] = 0; 
        set_foot_motion_done(1);
    }
}

void turn_right(MotionController_t* controller){
    MotorState* p_motor1 = &controller->motor1;
    MotorState* p_motor2 = &controller->motor2;
    uint32_t current_time = get_sys_time_ms();
    static bool first_time = true;
    static bool onetime_triggered = false;
    static uint32_t timeout_limit = 0;
    if(first_time){
        controller->motor1 = (MotorState){
          .id = 1,
          .start_time = current_time,
          .state = STATE_SWING_FORWARD, 
          .cmd_sent = false,           
          .pos_front = 2048 + 200,
          .pos_back = 2048 - 400,
          .speed_forward = 8000,    //11600/2
          .speed_back = 6000,
          .blind_ratio = 0.85,
        };
        p_motor1->forward_estimated_ms = calc_interval_ms(p_motor1->pos_front, p_motor1->pos_back, p_motor1->speed_forward);
        p_motor1->back_estimated_ms = calc_interval_ms(p_motor1->pos_back, p_motor1->pos_front, p_motor1->speed_back);

        controller->motor2 = (MotorState){
            .id = 2,
            .state = STATE_IDLE,        
            .cmd_sent = false,
            .pos_front = 2048 - 150 ,
            .pos_back = 2048 - 550,
            .speed_forward = 9000,        
            .speed_back = 6000,
            .blind_ratio = 0.85,
        };

        p_motor2->forward_estimated_ms = calc_interval_ms(p_motor2->pos_front, p_motor2->pos_back, p_motor2->speed_forward);
        p_motor2->back_estimated_ms = calc_interval_ms(p_motor2->pos_back, p_motor2->pos_front, p_motor2->speed_back);
        onetime_triggered = false;
        first_time = false;
    }

    if(p_motor2->state == STATE_IDLE && !first_time&& !onetime_triggered) { 
        if(current_time >= p_motor1->start_time + p_motor1->forward_estimated_ms){
            p_motor2->state = STATE_SWING_FORWARD;
            p_motor2->cmd_sent = false; 
            onetime_triggered = true;
        }
    }

    MotorState* motors[] = {p_motor1, p_motor2};
    for (int i = 0; i < 2; i++) {
        MotorState* m = motors[i];
        uint32_t blind_window = 0;
        int16_t current_pos = 0;
        switch (m->state) {
            case STATE_SWING_FORWARD:
                if (!m->cmd_sent) {
                    JS_Move_Speed_to_Pos(m->id, m->pos_back, m->speed_forward);
                    if(m->id == 1) pwm_servo_move_to_deg(8,servo_deg_limit[k_duck_servo_id8_min]*0.9);
                    m->cmd_sent = true;
                    m->last_cmd_time = current_time;
                }
                timeout_limit = m->forward_estimated_ms * 1.5;
                if (timeout_limit < 400)  timeout_limit = 400;  //minimum timeout
                if (m->cmd_sent) {
                    blind_window = (uint32_t)(m->forward_estimated_ms * m->blind_ratio);
                    if ((current_time - m->last_cmd_time) < blind_window) {
                        // Do nothing (Let motor run)
                    } 
                    else {
                        if (Get_Present_Position(m->id, &current_pos)) {
                            int16_t diff = abs(m->pos_back - current_pos);
                            if (diff < ARRIVAL_THRESHOLD) {
                                m->state = STATE_SWING_BACK; 
                                m->cmd_sent = false; 
                            }      
                        }
                        if ((current_time - m->last_cmd_time) > timeout_limit) {
                             m->state = STATE_SWING_BACK; 
                             m->cmd_sent = false; 
                        }
                    }
                }
                break;

            case STATE_SWING_BACK:
                if (!m->cmd_sent) {
                    JS_Move_Speed_to_Pos(m->id, m->pos_front, m->speed_back);
                    if(m->id == 1) pwm_servo_move_to_deg(8,servo_deg_limit[k_duck_servo_id8_max]*0.8);
                    m->cmd_sent = true;
                    m->last_cmd_time = current_time;
                }
                timeout_limit = m->back_estimated_ms * 1.5;
                if (timeout_limit < 400)  timeout_limit = 400;  //minimum timeout
                if (m->cmd_sent) {
                    blind_window = (uint32_t)(m->back_estimated_ms * m->blind_ratio);
                    
                    if ((current_time - m->last_cmd_time) < blind_window) {
                        // Do nothing (Let motor run)
                    }
                    else{
                        if (Get_Present_Position(m->id, &current_pos)) {
                            int16_t diff = abs(m->pos_front - current_pos);
                            if (diff < ARRIVAL_THRESHOLD) {
                                m->state = STATE_IDLE; 
                                m->cmd_sent = false; 
                            }      
                        }
                        if ((current_time - m->last_cmd_time) > timeout_limit) {
                             m->state = STATE_IDLE; 
                             m->cmd_sent = false; 
                        }
                    }
                }
                break;

            case STATE_IDLE:
                break;
        }
    }

    if(p_motor1->state == STATE_IDLE && p_motor2->state == STATE_IDLE && !first_time){
        set_avoid_motion_done(1);
        set_foot_motion_done(1);
        first_time = true; 
    }
}

void turn_left(MotionController_t* controller){
    MotorState* p_motor1 = &controller->motor1;
    MotorState* p_motor2 = &controller->motor2;
    uint32_t current_time = get_sys_time_ms();
    static bool first_time = true;
    static bool onetime_triggered = false;
    static uint32_t timeout_limit = 0;
    if(first_time){

        controller->motor1 = (MotorState){
          .id = 1,
          .state = STATE_IDLE,         
          .cmd_sent = false,           
          .pos_front = 2048 + 150,     
          .pos_back = 2048 + 550,                 
          .speed_forward = 9000,   
          .speed_back = 6000,   
          .blind_ratio = 0.85,
        };
        p_motor1->forward_estimated_ms = calc_interval_ms(p_motor1->pos_front, p_motor1->pos_back, p_motor1->speed_forward);
        p_motor1->back_estimated_ms = calc_interval_ms(p_motor1->pos_back, p_motor1->pos_front, p_motor1->speed_back);

        controller->motor2 = (MotorState){
            .id = 2,
            .start_time = current_time, 
            .state = STATE_SWING_FORWARD, 
            .cmd_sent = false,
            .pos_front = 2048 - 200,     
            .pos_back = 2048 + 400, 
            .speed_forward = 8000,    //
            .speed_back = 6000,      // 
            .blind_ratio = 0.85,
        };
        p_motor2->forward_estimated_ms = calc_interval_ms(p_motor2->pos_front, p_motor2->pos_back, p_motor2->speed_forward);
        p_motor2->back_estimated_ms = calc_interval_ms(p_motor2->pos_back, p_motor2->pos_front, p_motor2->speed_back);
        onetime_triggered = false;
        first_time = false;
    }

    if(p_motor1->state == STATE_IDLE && !first_time && !onetime_triggered) { 
        if(current_time >= p_motor2->start_time + p_motor2->forward_estimated_ms){
            p_motor1->state = STATE_SWING_FORWARD;
            p_motor1->cmd_sent = false; 
            onetime_triggered = true;
        }
    }

    MotorState* motors[] = {p_motor1, p_motor2};
    for (int i = 1; i >= 0; i--) {
        MotorState* m = motors[i];
        uint32_t blind_window = 0;
        int16_t current_pos = 0;
        switch (m->state) {
            case STATE_SWING_FORWARD:
                if (!m->cmd_sent) {
                    JS_Move_Speed_to_Pos(m->id, m->pos_back, m->speed_forward);
                    if(m->id == 2) pwm_servo_move_to_deg(7,servo_deg_limit[k_duck_servo_id7_max]*0.9);
                    m->cmd_sent = true;
                    m->last_cmd_time = current_time;
                }
                timeout_limit = m->forward_estimated_ms * 1.5;
                if (timeout_limit < 400)  timeout_limit = 400;  //minimum timeout
                if (m->cmd_sent) {
                    blind_window = (uint32_t)(m->forward_estimated_ms * m->blind_ratio);
                    if ((current_time - m->last_cmd_time) < blind_window) {
                        // Do nothing (Let motor run)
                    } 
                    else {
                        if (Get_Present_Position(m->id, &current_pos)) {
                            int16_t diff = abs(m->pos_back - current_pos);
                            if (diff < ARRIVAL_THRESHOLD) {
                                m->state = STATE_SWING_BACK; 
                                m->cmd_sent = false; 
                            }      
                        }
                        // 超時保護
                        if ((current_time - m->last_cmd_time) > timeout_limit) {
                             m->state = STATE_SWING_BACK; 
                             m->cmd_sent = false; 
                        }
                    }
                }
                break;

            case STATE_SWING_BACK:
                if (!m->cmd_sent) {
                    JS_Move_Speed_to_Pos(m->id, m->pos_front, m->speed_back);
                    if(m->id == 2) pwm_servo_move_to_deg(7,servo_deg_limit[k_duck_servo_id7_min]*0.5);
                    m->cmd_sent = true;
                    m->last_cmd_time = current_time;
                }
                timeout_limit = m->back_estimated_ms * 1.5;
                if (timeout_limit < 400)  timeout_limit = 400;  //minimum timeout
                if (m->cmd_sent) {
                    blind_window = (uint32_t)(m->back_estimated_ms * m->blind_ratio);
                    
                    if ((current_time - m->last_cmd_time) < blind_window) {
                        // Do nothing (Let motor run)
                    }
                    else{
                        if (Get_Present_Position(m->id, &current_pos)) {
                            int16_t diff = abs(m->pos_front - current_pos);
                            if (diff < ARRIVAL_THRESHOLD) {
                                m->state = STATE_IDLE; 
                                m->cmd_sent = false; 
                            }      
                        }
                        // 超時保護
                        if ((current_time - m->last_cmd_time) > timeout_limit) {
                             m->state = STATE_IDLE; 
                             m->cmd_sent = false; 
                        }
                    }
                }
                break;

            case STATE_IDLE:
                break;
        }
    }

    if(p_motor1->state == STATE_IDLE && p_motor2->state == STATE_IDLE && !first_time){
        set_avoid_motion_done(1);
        set_foot_motion_done(1);
        first_time = true; 
    }
}

void stop(MotionController_t* controller,uint8_t rounds){

    MotorState* p_motor1 = &controller->motor1;
    MotorState* p_motor2 = &controller->motor2;
    uint32_t current_time = get_sys_time_ms();
    static bool first_time = true;
    static uint8_t round_cnt[2] = {0};
    static uint32_t timeout_limit = 0;

    if(first_time){
        pwm_servo_move_to_deg(8, servo_deg_limit[k_duck_servo_id8_min] * 0.7); 
        pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_max] * 0.55);
        controller->motor1 = (MotorState){
          .id = 1,
          .start_time = current_time,
          .state = STATE_SWING_FORWARD,
          .cmd_sent = false,          
          .pos_front = 2048 +150,
          .pos_back = 2048 + 550 ,
          .speed_forward = 11600*0.75*0.5,  //  500
          .speed_back = 11600*0.75,//500
          .blind_ratio = 0.85,
        };
        
        p_motor1->forward_estimated_ms = calc_interval_ms(p_motor1->pos_front, p_motor1->pos_back, p_motor1->speed_forward);
        p_motor1->back_estimated_ms = calc_interval_ms(p_motor1->pos_back, p_motor1->pos_front, p_motor1->speed_back);

        controller->motor2 = (MotorState){
            .id = 2,
            .state = STATE_IDLE,        
            .cmd_sent = false,
            .pos_front = 2048 - 150,
            .pos_back = 2048 - 550 ,
            .speed_forward = 11600*0.75*0.5,       // 500
            .speed_back = 11600*0.75,//500
            .blind_ratio = 0.85,
        };
        p_motor2->forward_estimated_ms = calc_interval_ms(p_motor2->pos_front, p_motor2->pos_back, p_motor2->speed_forward);
        p_motor2->back_estimated_ms = calc_interval_ms(p_motor2->pos_back, p_motor2->pos_front, p_motor2->speed_back);
        round_cnt[0] = 0;
        round_cnt[1] = 0;
        first_time = false;
    }

    if(p_motor2->state == STATE_IDLE && !first_time) {
        if(p_motor1->state == STATE_SWING_BACK){ //current_time >= p_motor1->start_time + p_motor1->forward_estimated_ms
            p_motor2->state = STATE_SWING_FORWARD;
            p_motor2->cmd_sent = false;
        }
    }

    MotorState* motors[] = {p_motor1, p_motor2};
    for (int i = 0; i < 2; i++) {
        MotorState* m = motors[i];
        uint32_t blind_window = 0;
        int16_t current_pos = 0;

        switch (m->state) {
            case STATE_SWING_FORWARD:
                if (!m->cmd_sent) {
                    JS_Move_Speed_to_Pos(m->id, m->pos_back, m->speed_forward);
                    m->cmd_sent = true;
                    m->last_cmd_time = current_time;
                    timeout_limit = m->forward_estimated_ms * 1.5;
                    if (timeout_limit < 400)  timeout_limit = 400;  //minimum timeout
                }

                if (m->cmd_sent) {
                    blind_window = (uint32_t)(m->forward_estimated_ms * m->blind_ratio);
                    if ((current_time - m->last_cmd_time) < blind_window) {
                        // Do nothing (Let motor run)
                    }
                    else {
                        if (Get_Present_Position(m->id, &current_pos)) {
                            int16_t diff = abs(m->pos_back - current_pos);
                            if (diff < ARRIVAL_THRESHOLD) {
                                m->state = STATE_SWING_BACK;
                                m->cmd_sent = false;
                            }      
                        }
                        if ((current_time - m->last_cmd_time) > timeout_limit) {
                             m->state = STATE_SWING_BACK;
                             m->cmd_sent = false;
                        }
                    }
                }
                break;



            case STATE_SWING_BACK:

                if (!m->cmd_sent) {
                    JS_Move_Speed_to_Pos(m->id, m->pos_front, m->speed_back);
                    m->cmd_sent = true;
                    m->last_cmd_time = current_time;
                    timeout_limit = m->back_estimated_ms * 1.5;
                    if (timeout_limit < 400)  timeout_limit = 400;  //minimum timeout
                }
                if (m->cmd_sent) {
                    blind_window = (uint32_t)(m->back_estimated_ms * m->blind_ratio);
                    if ((current_time - m->last_cmd_time) < blind_window) {
                        // Do nothing (Let motor run)
                    }
                    else{
                        if (Get_Present_Position(m->id, &current_pos)) {
                            int16_t diff = abs(m->pos_front - current_pos);
                            if (diff < ARRIVAL_THRESHOLD) {
                                if(round_cnt[i] > rounds ){
                                    m->state = STATE_IDLE;
                                    m->cmd_sent = false;
                                }else{
                                    m->state = STATE_SWING_FORWARD;
                                    m->cmd_sent = false;                                
                                }
                                round_cnt[i]++;
                            }else if ((current_time - m->last_cmd_time) > timeout_limit) {
                            if(round_cnt[i] > rounds ){
                                m->state = STATE_IDLE;
                                m->cmd_sent = false;                               
                                
                            }else {
                                m->state = STATE_SWING_FORWARD;
                                m->cmd_sent = false;
                            }
                            round_cnt[i]++;
                            }   
                        }
                    }
                }
                break;
            case STATE_IDLE:
                break;
        }
    }
    if(p_motor1->state == STATE_IDLE && p_motor2->state == STATE_IDLE && !first_time){
        first_time = true;
        round_cnt[0] = 0;
        round_cnt[1] = 0; 
        set_foot_motion_done(1);
    }
}

void idle_N_ms(MotionController_t* controller,uint16_t ms){
    static bool first_time = true;
    static uint32_t motion_start_time = 0;
    uint32_t current_time = get_sys_time_ms();
    if(first_time){
        motion_start_time = current_time;
        first_time = false;
    }   
    
    JS_Move_Speed_to_Pos(1, 2048, 1000);
    osDelay(10);
    JS_Move_Speed_to_Pos(2, 2048, 1000);
    if ((current_time - motion_start_time) >= ms) {     
        set_avoid_motion_done(1);
        set_foot_motion_done(1);
        first_time = true;
    }       

}


uint32_t calc_interval_ms(int16_t now_pos, int16_t goal_pos, uint16_t speed){
  uint32_t interval_ms = 0;
  interval_ms = (uint32_t)(abs(goal_pos - now_pos)*1000/speed);
  return interval_ms;
}


//----------------設定馬達參數函式----------------//
void Write_Byte(uint8_t id, uint8_t addr, uint8_t value) {
    uint8_t data[2];
    data[0] = addr;
    data[1] = value;
    JS_HalfDuplex_Send_Data(id, (enum js_inst)WRITE, 2, data);
}

void Set_ID(uint8_t original_id, uint8_t new_id) {
    Write_Byte(original_id, ctrl_table_addr[CTRL_IDX_LOCK_FLAG], 0);
    osDelay(10); 

    JS_Torque_EN(original_id, 0);
    osDelay(20);

    uint8_t data[2];
    data[0] = ctrl_table_addr[CTRL_IDX_ID]; 
    data[1] = new_id;
    JS_HalfDuplex_Send_Data(original_id, (enum js_inst)WRITE, 2, data);
    osDelay(10); 

    Write_Byte(new_id, ctrl_table_addr[CTRL_IDX_LOCK_FLAG], 1);
    osDelay(10);

    JS_Torque_EN(new_id, 1);
    osDelay(20);
}
void Set_2048_Pos(uint8_t id) {
    Write_Byte(id, ctrl_table_addr[CTRL_IDX_LOCK_FLAG], 0);
    osDelay(10); 

    JS_Torque_EN(id, 128);
    osDelay(20);

    Write_Byte(id, ctrl_table_addr[CTRL_IDX_LOCK_FLAG], 1);
    osDelay(10);

    JS_Torque_EN(id, 1);
    osDelay(20);
}
void Set_motor_baud_rate(uint8_t id, uint8_t mode) {
    Write_Byte(id, ctrl_table_addr[CTRL_IDX_LOCK_FLAG], 0);
    osDelay(10); 

    JS_Torque_EN(id, 0);
    osDelay(20);

    uint8_t data[2];
    data[0] = ctrl_table_addr[CTRL_IDX_BAUD_RATE]; 
    data[1] = mode;
    JS_HalfDuplex_Send_Data(id, (enum js_inst)WRITE, 2, data);
    osDelay(10); 

    Write_Byte(id, ctrl_table_addr[CTRL_IDX_LOCK_FLAG], 1);
    osDelay(10);

    JS_Torque_EN(id, 1);
    osDelay(20);
}
// 將指定 ID 的 STS3215 回復原廠設定
// 執行後馬達會自動重啟，所有 EEPROM 參數（ID、Baud Rate、角度限制等）將回到預設值
// 注意：若同時對多顆馬達廣播，重啟後所有馬達 ID 均變為 1，需逐顆重新設定
void JS_FactoryReset(const uint8_t id) {
    // 解鎖 EEPROM（Lock = 0）
    uint8_t unlock[2] = {ctrl_table_addr[CTRL_IDX_LOCK_FLAG], 0x00};
    JS_HalfDuplex_Send_Data(id, (enum js_inst)WRITE, 2, unlock);
    osDelay(10);

    // 發送 Factory Reset 指令（0x06），無參數
    JS_HalfDuplex_Send_Data(id, (enum js_inst)FACTORY_RST, 0, NULL);

    // 等待馬達完成重啟（STS3215 重啟約需 300~500ms）
    osDelay(500);
}

//----------------設定馬達參數函式----------------//




//----------------正弦波柔和擺動函式----------------//
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// 正弦波插值結構
typedef struct {
    int16_t center_pos;      // 中心位置
    int16_t amplitude;       // 振幅 (半峰值)
    uint32_t period_ms;      // 週期 (ms)
    uint32_t start_time;     // 開始時間
    float phase_offset;      // 相位偏移 (rad)
    uint8_t id;              // 馬達ID
    bool active; 
    float duty;              // 前半段占整個週期的比例
    int16_t normal_pos; 
} SineMotion_t;

// 計算正弦波位置
static int16_t calc_sine_position(SineMotion_t* motion, uint32_t current_time) {
    if (!motion->active) return motion->normal_pos;
    
    uint32_t elapsed = current_time - motion->start_time;
    
    float u = ((float)elapsed / (float)motion->period_ms) + (motion->phase_offset / (2.0f * M_PI));
    
    u = fmodf(u, 1.0f);
    if (u < 0.0f) u += 1.0f;

    float q;
    float waveform;

    if (u < motion->duty) {
        q = u / motion->duty;
        waveform = cosf(M_PI * q);
    } else {
        q = (u - motion->duty) / (1.0f - motion->duty);
        waveform = -cosf(M_PI * q);
    }

    float pos = motion->center_pos + motion->amplitude * waveform;
    return (int16_t)pos;
}

// 正弦波直走函式
void go_straight_sine(MotionController_t* controller, uint8_t rounds, int8_t mode) {
    static bool first_time = true;
    static SineMotion_t sine_motor1, sine_motor2;
    static uint8_t completed_rounds = 0;
    static uint32_t motion_start_time = 0;
    
    uint32_t current_time = get_sys_time_ms();
    
    if (first_time) {
        sine_motor1 = (SineMotion_t){
            .id = 1,
            .center_pos = 2048 - 112,          
            .amplitude = 512,                   
            .period_ms = 400,                  
            .start_time = current_time,
            .phase_offset = 0.0f,               
            .active = true,
            .duty = 0.2f, 
            .normal_pos = 2048,
        };
        
        sine_motor2 = (SineMotion_t){
            .id = 2,
            .center_pos = 2048 + 112,        
            .amplitude = -512,                 
            .period_ms = 400,                   
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = false,
            .duty = 0.2f,
            .normal_pos = 2048,
        };
        
        if(mode == 1){
            sine_motor1.period_ms = 600;
            sine_motor2.period_ms = 600;
            sine_motor1.duty = 0.4f;
            sine_motor2.duty = 0.4f;
        }
        motion_start_time = current_time;
        completed_rounds = 0;
        first_time = false;
    }

    if(!sine_motor2.active && current_time - motion_start_time >= sine_motor1.period_ms*0.5f) {
        sine_motor2.active = true;
        sine_motor2.start_time = current_time;  // 從 u=0 開始 與 motor1 形成 T/2 相位差
    }

    int16_t pos[2];
    uint16_t speed[2] = {11600, 11600};
    pos[0] = calc_sine_position(&sine_motor1, current_time);
    pos[1] = calc_sine_position(&sine_motor2, current_time);

    SYNC_Move_Speed_to_Pos(pos, speed);      
 
    uint32_t elapsed = current_time - motion_start_time;
    completed_rounds = elapsed / sine_motor1.period_ms;

    if (completed_rounds >= rounds) {
        // 讓馬達回到中心位置
        pos[0] = sine_motor1.center_pos;
        pos[1] = sine_motor2.center_pos;
        speed[0] = 5800;
        speed[1] = 5800;
        SYNC_Move_Speed_to_Pos(pos, speed);
        first_time = true;
        set_foot_motion_done(1);
    }
}

void floating(MotionController_t* controller, uint8_t rounds) {
    typedef enum {
        FLOAT_INIT,
        FLOAT_FLAP,
        FLOAT_WAIT,
    } FloatState_t;

    static FloatState_t state = FLOAT_INIT;
    static SineMotion_t sine_motor1, sine_motor2;
    static uint8_t completed_rounds = 0;
    static uint32_t phase_start_time = 0;

    uint32_t current_time = get_sys_time_ms();
    int16_t pos[2];
    uint16_t speed[2] = {11600, 11600};

    if (state == FLOAT_INIT) {
        sine_motor1 = (SineMotion_t){
            .id = 1,
            .center_pos = 2048 - 225,
            .amplitude = 225,
            .period_ms = 400,
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = false,
            .duty = 0.3f,
            .normal_pos = 2048,
        };
        sine_motor2 = (SineMotion_t){
            .id = 2,
            .center_pos = 2048 + 225,
            .amplitude = -225,
            .period_ms = 400,
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = false,
            .duty = 0.3f,
            .normal_pos = 2048,
        };
        completed_rounds = 0;

        // 隨機選一支腳開始拍動（各 50% 機率）
        if (rand() % 2 == 0) {
            sine_motor1.active = true;
            sine_motor1.start_time = current_time;
        } else {
            sine_motor2.active = true;
            sine_motor2.start_time = current_time;
        }
        phase_start_time = current_time;
        state = FLOAT_FLAP;
    }

    if (state == FLOAT_FLAP) {
        pos[0] = calc_sine_position(&sine_motor1, current_time);
        pos[1] = calc_sine_position(&sine_motor2, current_time);
        SYNC_Move_Speed_to_Pos(pos, speed);

        // 等待一個完整周期結束
        if (current_time - phase_start_time >= sine_motor1.period_ms) {
            completed_rounds++;
            sine_motor1.active = false;
            sine_motor2.active = false;

            if (completed_rounds >= rounds) {
                // 所有輪次完成，回到自然位置
                pos[0] = sine_motor1.normal_pos;
                pos[1] = sine_motor2.normal_pos;
                speed[0] = 5800;
                speed[1] = 5800;
                SYNC_Move_Speed_to_Pos(pos, speed);
                state = FLOAT_INIT;
                set_foot_motion_done(1);
                return;
            }

            // 進入等待階段
            phase_start_time = current_time;
            state = FLOAT_WAIT;
        }
    }

    if (state == FLOAT_WAIT) {
        // 雙腳靜止等待 500ms
        pos[0] = sine_motor1.center_pos;
        pos[1] = sine_motor2.center_pos;
        speed[0] = 5800;
        speed[1] = 5800;
        SYNC_Move_Speed_to_Pos(pos, speed);

        if (current_time - phase_start_time >= 500) {
            // 隨機選下一支腳拍動（各 50% 機率）
            if (rand() % 2 == 0) {
                sine_motor1.active = true;
                sine_motor1.start_time = current_time;
                sine_motor2.active = false;
            } else {
                sine_motor2.active = true;
                sine_motor2.start_time = current_time;
                sine_motor1.active = false;
            }
            phase_start_time = current_time;
            state = FLOAT_FLAP;
        }
    }
}
// 正弦波右轉函式
void avoided_turnright_sine(MotionController_t* controller) {
    static bool first_time = true;
    static SineMotion_t sine_motor1, sine_motor2;
    static uint32_t motion_start_time = 0;
    static uint32_t total_duration_ms = 0;
    
    uint32_t current_time = get_sys_time_ms();
    
    if (first_time) {
        // 馬達1: 主要推進腳 (大振幅)
        sine_motor1 = (SineMotion_t){
            .id = 1,
            .center_pos = 2048 - 200,
            .amplitude = 300,                   // 較大振幅
            .period_ms = 500,
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = true,
            .duty = 0.2f, 
            .normal_pos = 2048,
        };
        
        // 馬達2: 轉向腳 (小振幅造成轉向)
        sine_motor2 = (SineMotion_t){
            .id = 2,
            .center_pos = 2048 ,           // 偏向一側
            .amplitude = -200,                   // 較小振幅
            .period_ms = 400,
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = false,
            .duty = 0.2f, 
            .normal_pos = 2048,
        };
        
        motion_start_time = current_time;
        uint32_t t1_end = sine_motor1.period_ms;
        uint32_t t2_end = sine_motor1.period_ms / 2 + sine_motor2.period_ms;
        total_duration_ms = (t1_end > t2_end) ? t1_end : t2_end;  
        first_time = false;
    }
    
    if(!sine_motor2.active && current_time - motion_start_time >= sine_motor1.period_ms*0.5f) {
        sine_motor2.active = true;
        sine_motor2.start_time = current_time;  // 從 u=0 開始 與 motor1 形成 T/2 相位差
    }

    int16_t pos[2];
    uint16_t speed[2] = {11600, 11600};
    pos[0] = calc_sine_position(&sine_motor1, current_time);
    pos[1] = calc_sine_position(&sine_motor2, current_time);

    SYNC_Move_Speed_to_Pos(pos, speed); 
    
    // PWM servo 配合動作
    float phase = (float)(current_time - motion_start_time) / (float)sine_motor1.period_ms;
    if (phase < sine_motor1.duty) {
        pwm_servo_move_to_deg(8,servo_deg_limit[k_duck_servo_id8_min]*0.9);
    } else {
        pwm_servo_move_to_deg(8,servo_deg_limit[k_duck_servo_id8_max]*0.8);
    }
    
    // 檢查是否完成
    SineMotion_t* motors[2] = {&sine_motor1, &sine_motor2};
    for(int i = 0; i < 2; i++) {
        if ((current_time - motors[i]->start_time) >= motors[i]->period_ms) {
            motors[i]->active = false;  

        }
    }
    if ((current_time - motion_start_time) >= total_duration_ms) {
        JS_Move_Speed_to_Pos(1, motors[0]->normal_pos, 500);
        JS_Move_Speed_to_Pos(2, motors[1]->normal_pos, 500);        
        set_avoid_motion_done(1);
        set_foot_motion_done(1);
        first_time = true;
    }   
}

// 正弦波左轉函式
void avoided_turn_left_sine(MotionController_t* controller) {
    static bool first_time = true;
    static SineMotion_t sine_motor1, sine_motor2;
    static uint32_t motion_start_time = 0;
    static uint32_t total_duration_ms = 0;
    
    uint32_t current_time = get_sys_time_ms();
    
    if (first_time) {
        // 馬達1: 轉向腳 (小振幅，延遲 T2/2 後啟動)
        sine_motor1 = (SineMotion_t){
            .id = 1,
            .center_pos = 2048,
            .amplitude = 200,
            .period_ms = 400,
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = false,
            .duty = 0.2f,
            .normal_pos = 2048,
        };

        // 馬達2: 主要推進腳 (大振幅，先啟動)
        sine_motor2 = (SineMotion_t){
            .id = 2,
            .center_pos = 2048 + 200,
            .amplitude = -300,             
            .period_ms = 500,
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = true,
            .duty = 0.2f,
            .normal_pos = 2048,
        };
        
        motion_start_time = current_time;
        uint32_t motor2_end = sine_motor2.period_ms;
        uint32_t motor1_end = sine_motor2.period_ms / 2 + sine_motor1.period_ms;
        total_duration_ms = (motor2_end > motor1_end) ? motor2_end : motor1_end;
        first_time = false;
    }

    if (!sine_motor1.active && current_time - motion_start_time >= sine_motor2.period_ms * 0.5f) {
        sine_motor1.active = true;
        sine_motor1.start_time = current_time;  // 從 u=0 開始，與 motor2 形成 T/2 相位差
    }

    int16_t pos[2];
    uint16_t speed[2] = {11600, 11600};
    pos[0] = calc_sine_position(&sine_motor1, current_time);
    pos[1] = calc_sine_position(&sine_motor2, current_time);

    SYNC_Move_Speed_to_Pos(pos, speed);

    // PWM servo 配合動作
    float phase = (float)(current_time - motion_start_time) / (float)sine_motor2.period_ms;
    if (phase < sine_motor2.duty) {
        pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_max] * 0.9);
    } else {
        pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_min]*0.5);
    }

    // 個別馬達完成追蹤
    SineMotion_t* motors[2] = {&sine_motor1, &sine_motor2};
    for (int i = 0; i < 2; i++) {
        if ((current_time - motors[i]->start_time) >= motors[i]->period_ms) {
            motors[i]->active = false;
        }
    }

    // 檢查整體動作是否完成
    if ((current_time - motion_start_time) >= total_duration_ms) {
        JS_Move_Speed_to_Pos(1, motors[0]->normal_pos, 500);
        JS_Move_Speed_to_Pos(2, motors[1]->normal_pos, 500);
        set_foot_motion_done(1);
        set_avoid_motion_done(1);
        first_time = true;
    }
}
void turnright_sine(MotionController_t* controller) {
    static bool first_time = true;
    static SineMotion_t sine_motor1, sine_motor2;
    static uint32_t motion_start_time = 0;
    static uint32_t total_duration_ms = 0;
    
    uint32_t current_time = get_sys_time_ms();
    
    if (first_time) {
        // 馬達1: 主要推進腳 (大振幅)
        sine_motor1 = (SineMotion_t){
            .id = 1,
            .center_pos = 2048 - 112,
            .amplitude = 512,                   // 較大振幅
            .period_ms = 400,
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = true,
            .duty = 0.2f, 
            .normal_pos = 2048+400,
        };
        
        // 馬達2: 轉向腳 (小振幅造成轉向)
        sine_motor2 = (SineMotion_t){
            .id = 2,
            .center_pos = 2048 - 144 ,           // 偏向一側
            .amplitude = -256,                   // 較小振幅
            .period_ms = 400,
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = false,
            .duty = 0.4f, 
            .normal_pos = 2048-400,
        };
        
        motion_start_time = current_time;
        uint32_t t1_end = sine_motor1.period_ms;
        uint32_t t2_end = sine_motor1.period_ms / 2 + sine_motor2.period_ms;
        total_duration_ms = (t1_end > t2_end) ? t1_end : t2_end;  
        first_time = false;
    }
    
    if(!sine_motor2.active && current_time - motion_start_time >= sine_motor1.period_ms*0.5f) {
        sine_motor2.active = true;
        sine_motor2.start_time = current_time;  // 從 u=0 開始 與 motor1 形成 T/2 相位差
    }

        // 檢查是否完成
    SineMotion_t* motors[2] = {&sine_motor1, &sine_motor2};
    for(int i = 0; i < 2; i++) {
        if ((current_time - motors[i]->start_time) >= motors[i]->period_ms) {
            motors[i]->active = false;  

        }
    }
    if ((current_time - motion_start_time) >= total_duration_ms) {
        JS_Move_Speed_to_Pos(1, motors[0]->normal_pos, 500);
        JS_Move_Speed_to_Pos(2, motors[1]->normal_pos, 500);        
        set_avoid_motion_done(1);
        set_foot_motion_done(1);
        first_time = true;
    }   

    int16_t pos[2];
    uint16_t speed[2] = {11600, 11600};
    pos[0] = calc_sine_position(&sine_motor1, current_time);
    pos[1] = calc_sine_position(&sine_motor2, current_time);

    SYNC_Move_Speed_to_Pos(pos, speed); 
    
    // PWM servo 配合動作
    float phase = (float)(current_time - motion_start_time) / (float)sine_motor1.period_ms;
    if (phase < sine_motor1.duty) {
        pwm_servo_move_to_deg(8,servo_deg_limit[k_duck_servo_id8_min]*0.9);
    } else {
        pwm_servo_move_to_deg(8,servo_deg_limit[k_duck_servo_id8_max]*0.8);
    }
    
}
void turnleft_sine(MotionController_t* controller) {
    static bool first_time = true;
    static SineMotion_t sine_motor1, sine_motor2;
    static uint32_t motion_start_time = 0;
    static uint32_t total_duration_ms = 0;
    
    uint32_t current_time = get_sys_time_ms();
    
    if (first_time) {
        // 馬達1: 轉向腳 (小振幅，延遲 T2/2 後啟動)
        sine_motor1 = (SineMotion_t){
            .id = 1,
            .center_pos = 2048 + 144,
            .amplitude = 256,
            .period_ms = 400,
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = false,
            .duty = 0.4f,
            .normal_pos = 2048 + 400,
        };

        // 馬達2: 主要推進腳 (大振幅，先啟動)
        sine_motor2 = (SineMotion_t){
            .id = 2,
            .center_pos = 2048 + 112,
            .amplitude = -512,             
            .period_ms = 400,
            .start_time = current_time,
            .phase_offset = 0.0f,
            .active = true,
            .duty = 0.2f,
            .normal_pos = 2048 - 400,
        };
        
        motion_start_time = current_time;
        uint32_t motor2_end = sine_motor2.period_ms;
        uint32_t motor1_end = sine_motor2.period_ms / 2 + sine_motor1.period_ms;
        total_duration_ms = (motor2_end > motor1_end) ? motor2_end : motor1_end;
        first_time = false;
    }

    if (!sine_motor1.active && current_time - motion_start_time >= sine_motor2.period_ms * 0.5f) {
        sine_motor1.active = true;
        sine_motor1.start_time = current_time;  // 從 u=0 開始，與 motor2 形成 T/2 相位差
    }

    // 個別馬達完成追蹤
    SineMotion_t* motors[2] = {&sine_motor1, &sine_motor2};
    for (int i = 0; i < 2; i++) {
        if ((current_time - motors[i]->start_time) >= motors[i]->period_ms) {
            motors[i]->active = false;
        }
    }

    // 檢查整體動作是否完成
    if ((current_time - motion_start_time) >= total_duration_ms) {
        JS_Move_Speed_to_Pos(1, motors[0]->normal_pos, 500);
        JS_Move_Speed_to_Pos(2, motors[1]->normal_pos, 500);
        set_foot_motion_done(1);
        set_avoid_motion_done(1);
        first_time = true;
    }

    int16_t pos[2];
    uint16_t speed[2] = {11600, 11600};
    pos[0] = calc_sine_position(&sine_motor1, current_time);
    pos[1] = calc_sine_position(&sine_motor2, current_time);

    SYNC_Move_Speed_to_Pos(pos, speed);

    // PWM servo 配合動作
    float phase = (float)(current_time - motion_start_time) / (float)sine_motor2.period_ms;
    if (phase < sine_motor2.duty) {
        pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_max] * 0.9);
    } else {
        pwm_servo_move_to_deg(7, servo_deg_limit[k_duck_servo_id7_min]*0.5);
    }


}
//----------------正弦波柔和擺動函式----------------//