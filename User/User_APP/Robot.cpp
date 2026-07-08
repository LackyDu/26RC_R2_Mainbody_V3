/**
 * @file robot.cpp
 * @brief 人机交互控制逻辑
 */

/* Includes ------------------------------------------------------------------*/
#include "Robot.h"

// 启动标志位
uint8_t flag_weaponhead_start = 0;
uint8_t flag_sliderarm_start = 1;

/**
 * @brief 控制交互端初始化
 */
void Class_Robot::Init()
{
    // 取头初始化
    WeaponHead.Init();

    // 云台臂初始化
    YvntaiArm.Init();
}

void Class_Robot::WeapponHead_YvntaiArm_Init_Pos()
{
    // 取头初始化
    Gripper_Release;
    WeaponHead.CubicPlanner_x.Set_Target_t(GRIPPER_READY_ANGLE_X, 0.0f, 2.0f);
    WeaponHead.CubicPlanner_z.Set_Target_t(GRIPPER_READY_ANGLE_Z, 0.0f, 2.0f);
    WeaponHead.CubicPlanner_dm.Set_Target_t(0.0f, 0.0f, 2.0f);

    // 云台臂初始化
    YvntaiArm.CubicPlanner_x.Set_Target_t(301.0f, 0.0f, 2.0f);
    YvntaiArm.CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 2.0f);
    YvntaiArm.CubicPlanner_z.Set_Target_t(701.0f, 0.0f, 2.0f);
    YvntaiArm.up_mode = MODE_NOMAL;
}

/**
 * @brief TIM定时器中断定期检测模块是否存活
 *
 */
void Class_Robot::Task_100ms_Alive_PeriodElapsedCallback()
{

}

