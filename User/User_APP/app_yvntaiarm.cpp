#include "app_yvntaiarm.h"

uint8_t flag_catch200_begin = 0;

//========================================================================
//=========================== 以下是云台臂控制相关 =============================
//========================================================================
void Class_YvntaiArm::TIM_Task_PeriodElapsedCallback()
{
    if (flag_catch200_begin)
    {
        Arm_Catch_200();
        flag_catch200_begin = 0;
    }
}

void Class_YvntaiArm::Arm_Catch_200()
{
    CubicPlanner_x.Set_Target_t(730.0f, 0.0f, 0.7f);
    CubicPlanner_y.Set_Target_t(200.0f, 0.0f, 0.7f);
    CubicPlanner_z.Set_Target_t(250.0f, -1000.0f, 0.7f);
    vTaskDelay(700);
    CubicPlanner_x.Set_Target_t(760.0f, 0.0f, 0.6f);
    CubicPlanner_y.Set_Target_t(222.0f, 0.0f, 0.6f);
    CubicPlanner_z.Set_Target_t(50.0f, 0.0f, 0.6f);
    vTaskDelay(800);
    CubicPlanner_x.Set_Target_t(730.0f, 0.0f, 0.6f);
    CubicPlanner_y.Set_Target_t(200.0f, 0.0f, 0.6f);
    CubicPlanner_z.Set_Target_t(250.0f, 1000.0f, 0.6f);
    vTaskDelay(600);
    CubicPlanner_x.Set_Target_t(301.0f, 0.0f, 0.7f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.7f);
    CubicPlanner_z.Set_Target_t(701.0f, 0.0f, 0.7f);
    vTaskDelay(700);
}

//========================================================================
//=========================== 以下是云台臂硬件相关 =============================
//========================================================================
/**
 * @brief 初始化
 */
void Class_YvntaiArm::Init()
{
    // 达妙电机初始化
    motor_dm[0].Init(&hfdcan2, 0x00, 0x10, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 10.0f, 28.0f, 10.261194f);
    motor_dm[1].Init(&hfdcan2, 0x01, 0x11, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 10.0f, 28.0f, 10.261194f);
    motor_dm[2].Init(&hfdcan2, 0x02, 0x12, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 10.0f, 28.0f, 10.261194f);
    motor_dm[3].Init(&hfdcan2, 0x03, 0x13, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 10.0f, 28.0f, 10.261194f);

    // 转向4310
    motor_dm[0].Set_K_P(20.0f);
    motor_dm[0].Set_K_D(1.0f);
    // 底4340
    motor_dm[1].Set_K_P(120.0f);
    motor_dm[1].Set_K_D(2.0f);
    // 肘4340
    motor_dm[2].Set_K_P(120.0f);
    motor_dm[2].Set_K_D(5.0f);
    // 腕4310
    motor_dm[3].Set_K_P(80.0f);
    motor_dm[3].Set_K_D(2.0f);

    // 上电保存零点
    motor_dm[0].FDCAN_Send_Enter();
    HAL_Delay(100);
    motor_dm[1].FDCAN_Send_Enter();
    HAL_Delay(100);
    motor_dm[2].FDCAN_Send_Enter();
    HAL_Delay(100);
    motor_dm[3].FDCAN_Send_Enter();
    HAL_Delay(100);

    // 从当前位置开始规划
    Arm_Solve_FK();
    CubicPlanner_x.CubicPlanner_Reset(current_x);
    CubicPlanner_y.CubicPlanner_Reset(current_y);
    CubicPlanner_z.CubicPlanner_Reset(current_z);
    CubicPlanner_towards.CubicPlanner_Reset(current_towards_angle);
}

void Class_YvntaiArm::Arm_Solve_IK()
{
    // =================末端模式控制=================
    if (up_mode == MODE_NOMAL) CubicPlanner_towards.Set_Target_t(PI / 2.0f, 0.0f, 1.0f);
    else if (up_mode == MODE_HIGH) CubicPlanner_towards.Set_Target_t(0.0f, 0.0f, 1.0f);

    // =================末端长度反推手腕位置=================
    target_r = sqrtf(target_x * target_x + target_y * target_y);

    float wrist_z = target_z - cosf(CubicPlanner_towards.Get_Out_Pos()) * D3_UP;
    float wrist_r = target_r - sinf(CubicPlanner_towards.Get_Out_Pos()) * D3_UP;

    // =================大臂与小臂逆运动学解算=================
    float center_sq = wrist_z * wrist_z + wrist_r * wrist_r;
    float center = sqrtf(center_sq);

    float max_reach = D1_2 + D2_3;
    float min_reach = Math_Abs(D1_2 - D2_3);
    Math_Constrain(&center, min_reach, max_reach);
    center_sq = center * center;

    float d12_sq = D1_2 * D1_2;
    float d23_sq = D2_3 * D2_3;

    float cos_upper_center = (d12_sq + center_sq - d23_sq) / (2 * D1_2 * center);
    float cos_upper_fore = (d12_sq + d23_sq - center_sq) / (2 * D1_2 * D2_3);
    float cos_fore_center = (d23_sq + center_sq - d12_sq) / (2 * D2_3 * center);

    Math_Constrain(&cos_upper_center, -1.0f, 1.0f);
    Math_Constrain(&cos_upper_fore, -1.0f, 1.0f);
    Math_Constrain(&cos_fore_center, -1.0f, 1.0f);

    float angle_upper_center = acosf(cos_upper_center);
    float angle_upper_fore = acosf(cos_upper_fore);
    float angle_fore_center = acosf(cos_fore_center);
    float angle_center_base = atan2f(wrist_z, wrist_r);

    // 计算目标角度
    target_out_angle[0] = -atan2f(target_y, target_x);
    target_out_angle[1] = angle_upper_center + angle_center_base - 90.0f * DEG_TO_RAD;
    target_out_angle[2] = -(180.0f * DEG_TO_RAD - angle_upper_fore);
    target_out_angle[3] = -target_out_angle[1] - target_out_angle[2] - CubicPlanner_towards.Get_Out_Pos();

    target_motor_angle[0] = -target_out_angle[0] * 2.0f;
    target_motor_angle[1] = -target_out_angle[1] * 2.0f;
    target_motor_angle[2] = target_out_angle[2];
    target_motor_angle[3] = target_out_angle[3];

    // 计算目标力矩
    target_out_torque[1] = M1_2 * G * P1_2 * sinf(target_out_angle[1]) + M2_3 * G * (P1_2 * sinf(target_out_angle[1]) + P2_3 * sinf(target_out_angle[1] + target_out_angle[2])) + M3_UP * G * (P1_2 * sinf(target_out_angle[1]) + P2_3 * sinf(target_out_angle[1] + target_out_angle[2]) + P3_UP * sinf(target_out_angle[1] + target_out_angle[2] + target_out_angle[3]));
    target_out_torque[2] = M2_3 * G * P2_3 * sinf(target_out_angle[1] + target_out_angle[2]) + M3_UP * G * (P2_3 * sinf(target_out_angle[1] + target_out_angle[2]) + P3_UP * sinf(target_out_angle[1] + target_out_angle[2] + target_out_angle[3]));
    target_out_torque[3] = M3_UP * G * P3_UP * sinf(target_out_angle[1] + target_out_angle[2] + target_out_angle[3]);

    target_motor_torque[1] = target_out_torque[1] / 2.0f;
    target_motor_torque[2] = -target_out_torque[2];
    target_motor_torque[3] = -target_out_torque[3];
}

void Class_YvntaiArm::Arm_Solve_FK()
{
    // 获取真实角度
    current_motor_angle[0] = motor_dm[0].Get_Now_Angle(); // 云台
    current_motor_angle[1] = motor_dm[1].Get_Now_Angle(); // 大臂
    current_motor_angle[2] = motor_dm[2].Get_Now_Angle(); // 小臂
    current_motor_angle[3] = motor_dm[3].Get_Now_Angle(); // 手腕

    current_out_angle[0] = -current_motor_angle[0] / 2.0f;
    current_out_angle[1] = -current_motor_angle[1] / 2.0f;
    current_out_angle[2] = current_motor_angle[2];
    current_out_angle[3] = current_motor_angle[3];

    // 电机朝向角度累加
    current_towards_angle = -current_out_angle[1] - current_out_angle[2] - current_out_angle[3];

    // 吸盘实际坐标
    current_z = D1_2 * cosf(current_out_angle[1]) + D2_3 * cosf(current_out_angle[1] + current_out_angle[2]) + D3_UP * cosf(current_towards_angle);
    current_r = -D1_2 * sinf(current_out_angle[1]) - D2_3 * sinf(current_out_angle[1] + current_out_angle[2]) + D3_UP * sinf(current_towards_angle);
    current_x = current_r * cosf(current_out_angle[0]);
    current_y = -current_r * sinf(current_out_angle[0]);
}

void Class_YvntaiArm::Arm_Drive_Motors()
{
    // 输出值限幅
    Math_Constrain(&target_motor_angle[0], -7.0f, 0.1f);
    Math_Constrain(&target_motor_angle[1], -1.0f, 4.0f);
    Math_Constrain(&target_motor_angle[2], -2.0f, 0.0f);
    Math_Constrain(&target_motor_angle[3], -90.0f * DEG_TO_RAD, 90.0f * DEG_TO_RAD);

    // 三次多项式输入目标角度并计算
    motor_dm[0].Set_Control_Angle(target_motor_angle[0]);
    motor_dm[1].Set_Control_Angle(target_motor_angle[1]);
    motor_dm[2].Set_Control_Angle(target_motor_angle[2]);
    motor_dm[3].Set_Control_Angle(target_motor_angle[3]);

    // 设置静力矩
    motor_dm[1].Set_Control_Torque(target_motor_torque[1]);
    motor_dm[2].Set_Control_Torque(target_motor_torque[2]);
    motor_dm[3].Set_Control_Torque(target_motor_torque[3]);
}

void Class_YvntaiArm::TIM_5ms_PeriodElapsedCallback()
{
    CubicPlanner_x.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);
    CubicPlanner_y.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);
    CubicPlanner_z.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);
    CubicPlanner_towards.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);

    target_x = CubicPlanner_x.Get_Out_Pos();
    target_y = CubicPlanner_y.Get_Out_Pos();
    target_z = CubicPlanner_z.Get_Out_Pos();

    Arm_Solve_IK();
    Arm_Solve_FK();
    Arm_Drive_Motors();
}

void Class_YvntaiArm::TIM_1ms_PeriodElapsedCallback()
{
    for (uint8_t i = 0; i < 4; i++)
    {
        motor_dm[i].TIM_Send_PeriodElapsedCallback();
        vTaskDelay(1);
    }
}
