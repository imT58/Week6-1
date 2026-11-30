#include<stdint.h>
#include"main.h"

typedef struct                          //这个放电机的CAN的基本信�??
{
  CAN_HandleTypeDef *can_handle;//can句柄
  CAN_TxHeaderTypeDef txconf;   //can报文发�?�配置，包含电机做发送端时的ID�??
  uint32_t tx_mailbox;
  uint32_t tx_id;
  uint8_t tx_buff[8];           //临时存放发�?�的消息，最大为8
  uint8_t rx_buff[8];           //放接收的消息，用来处理数�?
  uint32_t rx_id;               //电机的ID
  uint8_t rx_len;               //接收长度
} CANInstance;

//放电机的反馈信息
typedef struct 
{
  //收到的原始数�??
  uint16_t ecd;           //刻度0-8192
  int16_t speed_rpm;      //转�?�，�?/分钟
  int16_t real_current;   //实际电流
  uint8_t temperature;    //温度

  //解析后的数据
  int16_t handled_current;//处理后的电流
  float speed_aps;        //角�?�度,�?/�?
  uint16_t last_ecd;       //上次读取的编码�??  
  float angle_single_round;//单圈角度，和编码按百分比对应

  float total_angle;         //总角度，正负表示方向
  int32_t total_round;      //总圈数，正负表示方向

}Motor_Measure;

void data_handling(CAN_HandleTypeDef *hcan, uint32_t fifox);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan);
void MotorInit(void);
void MotorCurrentSend(int16_t current);


extern CANInstance Motor1;
extern Motor_Measure Motor1_measure;//解析过的测量数据
