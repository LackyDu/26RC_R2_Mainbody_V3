/**
 * @file tsk_config_and_callback.cpp
 * @brief 用来存放初始化个人定义的回调函数
 *
 */
/* Includes start ------------------------------------------------------------------*/
// .Cpp file:
#include "tsk_config_and_callback.h"         // 包含自定义的头文件

// 添加 .cpp 的头文件
#include "drv_tim_h7.h"
#include "dvc_motor_dji_h7.h"
#include "drv_fdcan_h7.h"
#include "Robot.h"
#include "app_weaponhead.h"
#include "app_yvntaiarm.h"

// .C file:
extern "C" {
// 使用 C 语言链接方式
#include "UART_DMA_h7.h"
#include "vofa.h"
#include "vofa_setting.h"
#include "stdint.h"
#include "cmsis_os.h"
}

/* Includes end ------------------------------------------------------------------*/

/* 全局初始化完成标志位 ---------------------------------------------------------*/
volatile bool init_finished = false;
volatile bool init_flag = 0;
volatile bool ring_flag = 0;
/* 全局共享变量 ---------------------------------------------------------*/

//机器人战车 ———— R2！
Class_Robot R2;
/**
 * @brief FDCAN1 回调函数
 * @param FDCAN_RxMessage FDCAN1 收到的消息
 */
void Device_FDCAN1_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage)
{
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID)
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case (0x201):
            {
                R2.WeaponHead.motor_2006_x.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case (0x202):
            {
                R2.WeaponHead.motor_2006_z.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        default:
            break;
        }
    }
}

/**
 * @brief FDCAN2 回调函数
 * @param FDCAN_RxMessage FDCAN2 收到的消息
 */
void Device_FDCAN2_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage)
{
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID)
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case (0x05):
            {
                R2.YvntaiArm.motor_dm[0].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case (0x06):
            {
                R2.YvntaiArm.motor_dm[1].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case(0x07):
            {
                R2.YvntaiArm.motor_dm[2].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case(0x08):
            {
                R2.YvntaiArm.motor_dm[3].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case(0x0A):
            {
                R2.WeaponHead.motor_dm.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        default:
            break;
        }
    }
}

void Device_FDCAN3_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage)
{
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID)
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case (0x01):
            {
                R2.WeaponHead.briter_x.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case (0x02):
            {
                R2.WeaponHead.briter_z.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        default:
            break;
        }
    }
}

/**
 * @brief 初始化任务
 */
void Task_Init()
{
    HAL_Delay(2000);

    // FDCAN 总线初始化
    FDCAN_Init(&hfdcan1, Device_FDCAN1_Callback);
    FDCAN_Init(&hfdcan2, Device_FDCAN2_Callback);
    FDCAN_Init(&hfdcan3, Device_FDCAN3_Callback);

    // UART DMA初始化
    UART_DMA_Receive_init(&huart1, buffer_receive_1, buffer_receive_length_1); //配置串口1接收VOFA+
    UART_DMA_Receive_init(&huart7, buffer_receive_7, buffer_receive_length_7); //取头臂视觉
    UART_DMA_Receive_init(&huart10, buffer_receive_10, buffer_receive_length_10); //底盘通信

    // 使能调度时钟
    HAL_TIM_Base_Start_IT(&htim5);

    // PWM初始化
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);

    // 机器人战车!初始化
    R2.Init();

    // 初始化上电位置
    R2.WeapponHead_YvntaiArm_Init_Pos();

    init_finished = true;
    init_flag = true;
}

/**
 * @brief 存活检测函数10Hz
 */
void Alive_Detect_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        if (init_finished)
        {
            R2.Task_100ms_Alive_PeriodElapsedCallback();
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(100));
    }
}

/**
 * @brief Vofa串口数据发送任务 50Hz
 */
void Vofa_Transmit_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        tempFloat[0] = R2.YvntaiArm.CubicPlanner_x.Get_Out_Pos();
        tempFloat[1] = R2.YvntaiArm.CubicPlanner_y.Get_Out_Pos();
        tempFloat[2] = R2.YvntaiArm.CubicPlanner_z.Get_Out_Pos();
        // tempFloat[3] = R2.YvntaiArm.CubicPlanner_towards.Get_Out_Pos();
        // tempFloat[4] = R2.YvntaiArm.target_motor_angle[0];
        // tempFloat[5] = R2.YvntaiArm.target_motor_angle[1];
        // tempFloat[6] = R2.YvntaiArm.target_motor_angle[2];
        // tempFloat[7] = R2.YvntaiArm.target_motor_angle[3];
        // tempFloat[8] = R2.YvntaiArm.motor_dm[0].Get_Now_Angle();
        // tempFloat[9] = R2.YvntaiArm.motor_dm[1].Get_Now_Angle();
        // tempFloat[10] = R2.YvntaiArm.motor_dm[2].Get_Now_Angle();
        // tempFloat[11] = R2.YvntaiArm.motor_dm[3].Get_Now_Angle();
        tempFloat[3] = R2.YvntaiArm.current_x;
        tempFloat[4] = R2.YvntaiArm.current_y;
        tempFloat[5] = R2.YvntaiArm.current_z;
        tempFloat[6] = R2.YvntaiArm.target_motor_angle[0];
        tempFloat[7] = R2.YvntaiArm.target_out_angle[0];
        tempFloat[8] = R2.YvntaiArm.motor_dm[0].Get_Now_Angle();

        Vofa_Transmit(&huart1, 9);

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(20));
    }
}

/**
 * @VOFA控制 10Hz
 */
void Vofa_Control_Task(void* argument)
{
    while (1)
    {
        flag_catch200_begin = VofaData[15];
        flag_catch_deg200_begin = VofaData[16];
        flag_catch400_begin = VofaData[17];
        // R2.YvntaiArm.up_mode = (Enum_Up_Mode)VofaData[18];
        // R2.YvntaiArm.CubicPlanner_z.Set_Target_v(Vofa_Slider1 + 701.0f, 0.0f, 100.0f);
        // R2.YvntaiArm.CubicPlanner_y.Set_Target_v(Vofa_Slider2, 0.0f, 200.0f);
        // if (VofaData[16])//按键2
        // {
        //     R2.WeaponHead.briter_x.Set_Angle_Zero();
        //     R2.WeaponHead.briter_z.Set_Angle_Zero();
        // }
        vTaskDelay(100);
    }
}

/**
 * @取头逻辑 200Hz
 */
void Get_WeaponHead_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        R2.WeaponHead.TIM_Task_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/**
 * 云台臂 200Hz
 */
void YvnTaiArm_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        R2.YvntaiArm.TIM_Task_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/**
 * @brief 蜂鸣器任务,阴乐任务
 */
void Buzzer_Task(void* argument)
{
    while (1)
    {
        if (init_flag)
        {
            R2.Buzzer.After_Initialization();
            init_flag = 0;
        }
        if (ring_flag)
        {
            R2.Buzzer.Ring_once();
            ring_flag = 0;
        }
        vTaskDelay(50);
    }
}

/**
 * @轨迹规划 200Hz
 */
void Planner_Calculate_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        R2.WeaponHead.TIM_5ms_PeriodElapsedCallback();
        R2.YvntaiArm.TIM_5ms_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/**
 * @brief 大疆PID计算及CAN发送任务,1000Hz
 */
void PID_DJ_Calculate_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        R2.WeaponHead.TIM_1ms_PeriodElapsedCallback();
        TIM_1ms_FDCAN_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}

/**
 * @brief 达妙CAN发送任务
 */
void PID_DM_Calculate_Task(void* argument)
{
    while (1)
    {
        R2.WeaponHead.motor_dm.TIM_Send_PeriodElapsedCallback();
        vTaskDelay(1);
        R2.YvntaiArm.TIM_1ms_PeriodElapsedCallback();
    }
}

//C++ 接口————.c内执行.cpp的接口函数，勿删
void cpp_H7_HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    H7_HAL_TIM_PeriodElapsedCallback(htim);
}
