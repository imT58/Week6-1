#include"motor_ctrl.h"
#include"pid.h"
#include"motor_set.h"
#include"remote_ctrl.h"
#include "tim.h"
#include "main.h"


PIDInstance speed_PID;
PIDInstance angle_PID;

float angle_ref,angle_measure,angle_output;
float speed_ref,speed_measure,speed_output;
float output;

uint32_t time_cnt=0;


void MotorCtrlInit(void){
    PID_Init_Config_s speed_pid_config={
        .Kp=1.4f,
        .Ki=10.0f,
        .Kd=0.0f,
        .MaxOut=8000.0f,
        .IntegralLimit=3000.0f
    };

    PID_Init_Config_s angle_pid_config={
        .Kp=90.0f,
        .Ki=0.0f,
        .Kd=2.0f,
        .MaxOut=3000.0f,
        .IntegralLimit=0.0f,
    };

    PIDInit(&speed_PID,&speed_pid_config,0.001f);
    PIDInit(&angle_PID,&angle_pid_config,0.001f);

    HAL_TIM_Base_Start_IT(&htim6);
}

void MotorCtrlTask(void){
    if(ch_data.sw1>0)
    {//控制失能
        if(ch_data.sw2>0)
        {//大于0用速度环控制，小于0用角度环
            if(ch_data.sw3>0)
            {//大于0用遥控器，小于0用矩形波
                speed_ref=(float)(ch_data.rocker_r1)/784.0f*3000.0f;
                //电机的目标速度用摇杆值反映
            }
            else if(ch_data.sw3<0)
            {//用矩形波
                time_cnt++;//用TIM6计时
                if(time_cnt>=5000)
                {
                    if(speed_ref>=0)        speed_ref=-3000;
                    else if(speed_ref<0)    speed_ref=3000;
                    time_cnt=0;
                }
            }
            speed_measure=Motor1_measure.speed_aps;
            speed_output=PIDCalculate(&speed_PID,speed_measure,speed_ref);
        }
        else if(ch_data.sw2<0)
        {
            if(ch_data.sw3>0)
            {
                angle_ref+=(float)(ch_data.rocker_r1)/784.0f*360.0f*0.001f;
            }
            else if(ch_data.sw3<0){//用矩形波
                time_cnt++;
                if(time_cnt>=5000){//
                    time_cnt=0;
                    if(angle_ref>=0)    angle_ref=-180;
                    else if(angle_ref<0)angle_ref=180;
                }
            }
            angle_measure=Motor1_measure.total_angle;
            angle_output=PIDCalculate(&angle_PID,angle_measure,angle_ref);
            
            speed_ref=angle_output;//从这里开始进双环控制
            speed_measure=Motor1_measure.speed_aps;
            speed_output=PIDCalculate(&speed_PID,speed_measure,speed_ref);
        }
        output=speed_output;
        MotorCurrentSend((int16_t)output); 
    }
    else{//如果开关1关了就让电机失能
        MotorCurrentSend(0);
        PIDClear(&speed_PID);
        PIDClear(&angle_PID);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
    if(htim->Instance==TIM6){
        MotorCtrlTask();
    }
}
