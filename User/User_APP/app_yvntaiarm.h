#ifndef _APP_YVNTAIARM_H
#define _APP_YVNTAIARM_H

#include <sys/types.h>

#include "dvc_motor_dm_h7.h"
#include "dvc_motor_dji_h7.h"
#include "chassis_communication.h"
#include "alg_CubicPlanner.h"
#include "cmsis_os.h"

#define D1_2 355.0f
#define D2_3 365.0f
#define D3_UP 230.0f

#define G 9.81f
#define mg_KFS 5.0f
#define P1_2 0.2375f
#define P2_3 0.26867f
#define P3_UP 0.195f
#define M1_2 0.5945f
#define M2_3 0.617f
#define M3_UP 0.26f

#define Pump_Enable HAL_GPIO_WritePin(GPIOE,GPIO_PIN_9,GPIO_PIN_SET);
#define Pump_Disable HAL_GPIO_WritePin(GPIOE,GPIO_PIN_9,GPIO_PIN_RESET);
#define Is_Sucked (HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_RESET)

extern uint8_t flag_catch200_begin;
extern uint8_t flag_catch_deg200_begin;
extern uint8_t flag_catch400_begin;
extern uint8_t flag_catch0_begin;
extern uint8_t flag_put_begin;

/* 模式：末端状态定义 */
enum Enum_Up_Mode
{
    MODE_NOMAL,
    MODE_HIGH,
    MODE_CATCH,
    MODE_PUT,
    MODE_INIT,
};

class Class_YvntaiArm
{
public:
    uint8_t KFS_Count = 0;

    Enum_Up_Mode up_mode;
    bool is_circle_mode = false;
    float radius;
    Class_Motor_DM_Normal motor_dm[5];
    Class_CubicPlanner CubicPlanner_x;
    Class_CubicPlanner CubicPlanner_y;
    Class_CubicPlanner CubicPlanner_z;
    Class_CubicPlanner CubicPlanner_angle;
    Class_CubicPlanner CubicPlanner_towards;

    float target_x = 0.0f, target_y = 0.0f, target_z = 0.0f, target_r = 0.0f;
    float target_motor_angle[4], target_out_angle[4];
    float target_motor_torque[4], target_out_torque[4];

    float current_x = 0.0f, current_y = 0.0f, current_z = 0.0f, current_r = 0.0f;
    float current_motor_angle[4], current_out_angle[4];
    float current_towards_angle;

    void TIM_Task_PeriodElapsedCallback();
    void Arm_Catch_200();
    void Arm_Catch_DEG200();
    void Arm_Catch_400();
    void Arm_Catch_0();
    void Arm_Receive_KFS();
    void Arm_Put_KFS();
    bool Arm_Catched_Judgement(float target_z);
    void Init();
    void Arm_Solve_IK();
    void Calculate_Yvntai_Angle();
    void Static_Equilibrium();
    void Arm_Solve_FK();
    void Arm_Drive_Motors();
    void TIM_5ms_PeriodElapsedCallback();
    void TIM_1ms_PeriodElapsedCallback();

    inline void Set_Target_Pos(float _target_x, float _target_y, float _target_z);
};

inline void Class_YvntaiArm::Set_Target_Pos(float _target_x, float _target_y, float _target_z)
{
    target_x = _target_x;
    target_y = _target_y;
    target_z = _target_z;
}

#endif
