#include"motor_set.h"
#include"stdint.h"
#include"can.h"
#include"memory.h"
#include"main.h"

CANInstance Motor1;
Motor_Measure Motor1_measure;
const double PI=3.141592653589793f;
CAN_RxHeaderTypeDef rx_header;
CAN_FilterTypeDef can_filter_conf;

float alpha_current=0.5f;//电流数据的滤波系数�?�让数据变化更平滑�??
float alpha_speed=0.15f;//角�?�度数据的滤波系�?

void data_handling(CAN_HandleTypeDef *hcan,uint32_t fifox){
  //数据处理函数
  CAN_RxHeaderTypeDef rxconf;
  uint8_t can_rx_buff[8];//临时接收消息的数�?
  while(HAL_CAN_GetRxFifoFillLevel(hcan,fifox)){
    //在FIFO不为空的时�?�才进行处理
    HAL_CAN_GetRxMessage(hcan,fifox,&rxconf,can_rx_buff);
    if(hcan==Motor1.can_handle && rxconf.StdId==Motor1.rx_id){
      //用if判断是不是要处理的电�?,以后兼容更多电机�?
      Motor1.rx_len=rxconf.DLC;
      memcpy(Motor1.rx_buff,can_rx_buff,rxconf.DLC);
      //消息从临时数组拷贝到结构体里�?,�?要一个memory.h
      Motor1_measure.last_ecd=Motor1_measure.ecd;
      //拼接电机回传数据----------------------------------------
      Motor1_measure.ecd=((uint16_t)Motor1.rx_buff[0]<<8)|((uint16_t)Motor1.rx_buff[1]);
      Motor1_measure.speed_rpm=((uint16_t)Motor1.rx_buff[2]<<8)|((uint16_t)Motor1.rx_buff[3]);
      Motor1_measure.real_current=((uint16_t)Motor1.rx_buff[4]<<8)|((uint16_t)Motor1.rx_buff[5]);
      Motor1_measure.temperature=Motor1.rx_buff[6];
      //进一步处理数据得到更多信�?
      Motor1_measure.speed_aps=alpha_speed*Motor1_measure.speed_aps+(1.0f-alpha_speed)*(float)(Motor1_measure.speed_rpm*360/60);
      Motor1_measure.handled_current=alpha_current* Motor1_measure.handled_current+(1.0f-alpha_current)*(float)(Motor1_measure.real_current);
        //这里采用�?阶低通滤波的方式计算角�?�度和电流，让数据变化更平滑。系数可以在�?90行分别调整�??
      Motor1_measure.angle_single_round=Motor1_measure.ecd*360.0f/8192.0f;
      //多圈角度计算—�?�假设两次采样之间电机转过角度小�?180°---------------------------------
      if(Motor1_measure.ecd-Motor1_measure.last_ecd>4096){
        Motor1_measure.total_round--;
      }
      else if(Motor1_measure.ecd-Motor1_measure.last_ecd<-4096){
        Motor1_measure.total_round++;
      }
      Motor1_measure.total_angle=Motor1_measure.total_round*360+Motor1_measure.angle_single_round;

      return;
    }
  }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan){
  data_handling(hcan,CAN_RX_FIFO0);
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan){
  data_handling(hcan,CAN_RX_FIFO1);
}

void MotorInit(){
  Motor1.txconf.StdId=0x200;
  Motor1.txconf.IDE=CAN_ID_STD;
  Motor1.txconf.RTR=CAN_RTR_DATA;
  Motor1.txconf.DLC=8;
  Motor1.can_handle=&hcan1;
  Motor1.rx_id=0x201;//�?要过滤的电调发来的ID
  Motor1.tx_id=0x200;//发给电调的信息的ID
  //-------------------------------------
  static uint8_t can1_filter_idx=0,can2_filter_idx=14;//0-13给can1�?14-27给can2
  can_filter_conf.FilterMode=CAN_FILTERMODE_IDLIST;   //过滤器列表模�?
  can_filter_conf.FilterScale=CAN_FILTERSCALE_16BIT;  //�?要筛选的ID只有16�?
  can_filter_conf.FilterFIFOAssignment=(Motor1.tx_id&1)?CAN_RX_FIFO0:CAN_RX_FIFO1;
  //&1可以判断数的奇偶性，奇数则返回�?�？”后面的值，偶数则返回�?�：”后面的值�?�这是个if-else结构的精炼版�?
  can_filter_conf.SlaveStartFilterBank=14;            
  can_filter_conf.FilterIdLow=Motor1.rx_id<<5;
  can_filter_conf.FilterBank=Motor1.can_handle==&hcan1?(can1_filter_idx++):(can2_filter_idx++);         
  //依据结构体里的can句柄，判断要用的是不是can1，如果是就让can1的过滤器编号自增�?位�??
  //在多设备情况下，过滤器的初始分配�?般会多次执行“�?�择设备—�?�分配过滤器”的操作
  //用自增操作让分配过程的代码简洁成�?个循环，而非多次复制粘贴同一段内容�??
  can_filter_conf.FilterActivation=CAN_FILTER_ENABLE; //启用过滤�?
  HAL_CAN_ConfigFilter(Motor1.can_handle,&can_filter_conf);

  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO1_MSG_PENDING);
  HAL_CAN_Start(&hcan2);
  HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO1_MSG_PENDING);

}

void MotorCurrentSend(int16_t current){
    if(HAL_CAN_GetTxMailboxesFreeLevel(Motor1.can_handle)>0){
      //等待邮箱空闲的时候才进行发�?�操�?
      Motor1.tx_buff[0]=(uint8_t)(current>>8);
      Motor1.tx_buff[1]=(uint8_t)(current&0xff);//�?16位二进制数的�?8�?
      Motor1.tx_buff[2]=0;
      Motor1.tx_buff[3]=0;
      Motor1.tx_buff[4]=0;
      Motor1.tx_buff[5]=0;
      Motor1.tx_buff[6]=0;
      Motor1.tx_buff[7]=0;
      HAL_CAN_AddTxMessage(Motor1.can_handle,&Motor1.txconf,Motor1.tx_buff,&Motor1.tx_mailbox);
    }
}
