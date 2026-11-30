#include<stdint.h>
#include "main.h"

typedef struct{
  int16_t rocker_l;     //左水平
  int16_t rocker_l1;    //左竖直
  int16_t rocker_r;     //右水平
  int16_t rocker_r1;    //右竖直

  int16_t sw1;          //开关1
  int16_t sw2;          //2
  int16_t sw3;          //3
  int16_t sw4;          //4

  int16_t vr1;          //旋钮1
  int16_t vr2;          //2

  int16_t b_lose;       //帧丢失标志位
  int16_t er_protect;   //故障保护激活位
}rc_data;

void RemoteCtrlInit(void);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);


extern rc_data ch_data; //通道值。

