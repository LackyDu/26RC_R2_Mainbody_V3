#include "app_yvntaiarm.h"
#include "vofa_setting.h"

uint8_t flag_catch200_begin = 0;
uint8_t flag_catch_deg200_begin = 0;
uint8_t flag_catch400_begin = 0;
uint8_t flag_catch0_begin = 0;
uint8_t flag_put_begin = 0;
uint8_t flag_put_over = 0;
uint8_t flag_arm_init = 1;

//========================================================================
//=========================== 以下是云台臂控制相关 =============================
//========================================================================
void Class_YvntaiArm::TIM_Task_PeriodElapsedCallback()
{
    // 等待取头信号将臂使能
    while (!flag_weaponhead_start)
    {
        vTaskDelay(10);
    }

    // 首次运行回到准备位置
    if (flag_arm_init)
    {
        flag_arm_init = 0;

        up_mode = MODE_NOMAL;
        CubicPlanner_x.Set_Target_t(300.0f, 0.0f, 1.5f);
        CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 1.5f);
        CubicPlanner_z.Set_Target_t(700.0f, 0.0f, 1.5f);
    }

    // 给底盘发送的数据
    uint8_t buffer[3] = {CHASSIS_TX_HEADER, 0x05,CHASSIS_TX_TAIL};

    if (flag_catch200_begin)
    {
        Arm_Catch_200();
        HAL_UART_Transmit(&huart10, buffer, 3, 0xff);
        flag_catch200_begin = 0;
        Arm_Receive_KFS();
    }
    else if (flag_catch_deg200_begin)
    {
        Arm_Catch_DEG200();
        HAL_UART_Transmit(&huart10, buffer, 3, 0xff);
        flag_catch_deg200_begin = 0;
        Arm_Receive_KFS();
    }
    else if (flag_catch400_begin)
    {
        Arm_Catch_400();
        HAL_UART_Transmit(&huart10, buffer, 3, 0xff);
        flag_catch400_begin = 0;
        Arm_Receive_KFS();
    }
    else if (flag_catch0_begin)
    {
        Arm_Catch_0();
        HAL_UART_Transmit(&huart10, buffer, 3, 0xff);
        flag_catch0_begin = 0;
        Arm_Receive_KFS();
    }
    else if (flag_put_begin)
    {
        Arm_Put_KFS();
        flag_put_begin = 0;
    }
}

void Class_YvntaiArm::Arm_Catch_200()
{
    up_mode = MODE_CATCH;
    Pump_Enable;
    CubicPlanner_x.Set_Target_t(620.0f, 0.0f, 0.8f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.8f);
    CubicPlanner_z.Set_Target_t(300.0f, -500.0f, 0.8f);
    vTaskDelay(800);
    CubicPlanner_x.Set_Target_t(620.0f, 0.0f, 0.6f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.6f);
    CubicPlanner_z.Set_Target_t(220.0f, 0.0f, 0.6f);
    vTaskDelay(600);

    Arm_Catched_Judgement(220.0f);

    CubicPlanner_x.Set_Target_t(620.0f, 0.0f, 0.6f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.6f);
    CubicPlanner_z.Set_Target_t(300.0f, 500.0f, 0.6f);
    vTaskDelay(600);
    CubicPlanner_x.Set_Target_t(301.0f, 0.0f, 0.8f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.8f);
    CubicPlanner_z.Set_Target_t(701.0f, 0.0f, 0.8f);
    vTaskDelay(800);
}


void Class_YvntaiArm::Arm_Catch_DEG200()
{
    up_mode = MODE_CATCH;
    Pump_Enable;
    CubicPlanner_x.Set_Target_t(670.0f, 0.0f, 1.0f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 1.0f);
    CubicPlanner_z.Set_Target_t(0.0f, -500.0f, 1.0f);
    vTaskDelay(1000);
    CubicPlanner_x.Set_Target_t(670.0f, 0.0f, 0.8f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.8f);
    CubicPlanner_z.Set_Target_t(-160.0f, 0.0f, 0.8f);
    vTaskDelay(800);

    Arm_Catched_Judgement(-160.0f);

    CubicPlanner_x.Set_Target_t(670.0f, 0.0f, 0.8f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.8f);
    CubicPlanner_z.Set_Target_t(0.0f, 500.0f, 0.8f);
    vTaskDelay(800);
    CubicPlanner_x.Set_Target_t(301.0f, 0.0f, 1.0f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 1.0f);
    CubicPlanner_z.Set_Target_t(701.0f, 0.0f, 1.0f);
    vTaskDelay(1000);
}

void Class_YvntaiArm::Arm_Catch_400()
{
    up_mode = MODE_CATCH;
    Pump_Enable;
    CubicPlanner_x.Set_Target_t(620.0f, 0.0f, 1.0f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 1.0f);
    CubicPlanner_z.Set_Target_t(520.0f, -400.0f, 1.0f);
    vTaskDelay(1000);
    CubicPlanner_x.Set_Target_t(630.0f, 0.0f, 0.5f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.5f);
    CubicPlanner_z.Set_Target_t(450.0f, 0.0f, 0.5f);
    vTaskDelay(500);

    Arm_Catched_Judgement(450.0f);

    CubicPlanner_x.Set_Target_t(620.0f, 0.0f, 0.5f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.5f);
    CubicPlanner_z.Set_Target_t(520.0f, 400.0f, 0.5f);
    vTaskDelay(500);
    CubicPlanner_x.Set_Target_t(301.0f, 0.0f, 1.0f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 1.0f);
    CubicPlanner_z.Set_Target_t(701.0f, 0.0f, 1.0f);
    vTaskDelay(1000);
}

void Class_YvntaiArm::Arm_Catch_0()
{
    up_mode = MODE_CATCH;
    Pump_Enable;
    CubicPlanner_x.Set_Target_t(600.0f, 0.0f, 1.0f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 1.0f);
    CubicPlanner_z.Set_Target_t(140.0f, -200.0f, 1.0f);
    vTaskDelay(1000);
    CubicPlanner_x.Set_Target_t(600.0f, 0.0f, 0.5f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.5f);
    CubicPlanner_z.Set_Target_t(35.0f, 0.0f, 0.5f);
    vTaskDelay(500);

    Arm_Catched_Judgement(35.0f);

    CubicPlanner_x.Set_Target_t(600.0f, 0.0f, 0.5f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.5f);
    CubicPlanner_z.Set_Target_t(140.0f, 200.0f, 0.5f);
    vTaskDelay(500);
    CubicPlanner_x.Set_Target_t(301.0f, 0.0f, 1.0f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 1.0f);
    CubicPlanner_z.Set_Target_t(701.0f, 0.0f, 1.0f);
    vTaskDelay(1000);
}

bool Class_YvntaiArm::Arm_Catched_Judgement(float target_z)
{
    if ((uint8_t)Is_Sucked)
    {
        KFS_Count++;
        return true;
    }
    else
    {
        CubicPlanner_z.Set_Target_t(target_z - 15.0f, 0.0f, 0.5f);
        vTaskDelay(800);
        if ((uint8_t)Is_Sucked)
        {
            KFS_Count++;
            return true;
        }
        else
        {
            CubicPlanner_z.Set_Target_t(target_z - 15.0f, 0.0f, 0.5f);
            vTaskDelay(800);
            if ((uint8_t)Is_Sucked)
            {
                KFS_Count++;
                return true;
            }
            return false;
        }
    }
}

void Class_YvntaiArm::Arm_Receive_KFS()
{
    if (KFS_Count >= 2)
    {
        return;
    }
    // 竖起来归位
    up_mode = MODE_HIGH;
    CubicPlanner_x.Set_Target_t(150.0f, 0.0f, 1.0f);
    CubicPlanner_z.Set_Target_t(850.0f, 0.0f, 1.0f);
    vTaskDelay(1000);

    is_circle_mode = true;
    radius = 150.0f;
    CubicPlanner_angle.CubicPlanner_Reset(0.0f);
    CubicPlanner_angle.Set_Target_t(-PI, 0.0f, 1.5f);
    vTaskDelay(1600);
    CubicPlanner_x.CubicPlanner_Reset(target_x);
    CubicPlanner_y.CubicPlanner_Reset(target_y);
    is_circle_mode = false;
    up_mode = MODE_NOMAL;
    CubicPlanner_z.Set_Target_t(700.0f, 0.0f, 1.0f);
    vTaskDelay(1000);
    CubicPlanner_x.Set_Target_t(-250.0f, 0.0f, 1.5f);
    CubicPlanner_z.Set_Target_t(450.0f, 0.0f, 1.5f);
    vTaskDelay(1500);

    Pump_Disable;
    vTaskDelay(800);

    CubicPlanner_x.Set_Target_t(-301.0f, 0.0f, 0.8f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 0.8f);
    CubicPlanner_z.Set_Target_t(701.0f, 0.0f, 0.88f);
    vTaskDelay(800);
    is_circle_mode = true;
    radius = 301.0f;
    CubicPlanner_angle.CubicPlanner_Reset(-PI);
    CubicPlanner_angle.Set_Target_t(0.0f, 0.0f, 1.5f);
    vTaskDelay(1500);
    CubicPlanner_x.CubicPlanner_Reset(target_x);
    CubicPlanner_y.CubicPlanner_Reset(target_y);
    is_circle_mode = false;
}

void Class_YvntaiArm::Arm_Put_KFS()
{
    up_mode = MODE_PUT;
    CubicPlanner_x.Set_Target_t(50.0f, 0.0f, 1.2f);
    CubicPlanner_z.Set_Target_t(940.0f, 0.0f, 1.2f);
    vTaskDelay(1200);

    // 等待底盘到位
    while (!flag_put_over)
    {
        if (flag_catch0_begin || flag_catch200_begin || flag_catch_deg200_begin || flag_catch400_begin)
        {
            return;
        }
        vTaskDelay(10);
    }
    flag_put_over = 0;
    Pump_Disable;
    vTaskDelay(2000);

    // 发送已经松开
    uint8_t buffer[3] = {CHASSIS_TX_HEADER, 0x05,CHASSIS_TX_TAIL};
    HAL_UART_Transmit(&huart10, buffer, 3, 0xff);

    up_mode = MODE_NOMAL;
    CubicPlanner_x.Set_Target_t(301.0f, 0.0f, 1.0f);
    CubicPlanner_y.Set_Target_t(0.0f, 0.0f, 1.0f);
    CubicPlanner_z.Set_Target_t(701.0f, 0.0f, 1.0f);
    vTaskDelay(1000);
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
    motor_dm[0].Init(&hfdcan2, 0x05, 0x01, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 10.0f, 28.0f, 10.261194f);
    motor_dm[1].Init(&hfdcan2, 0x06, 0x02, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 10.0f, 28.0f, 10.261194f);
    motor_dm[2].Init(&hfdcan2, 0x07, 0x03, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 10.0f, 28.0f, 10.261194f);
    motor_dm[3].Init(&hfdcan2, 0x08, 0x04, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 10.0f, 28.0f, 10.261194f);

    // 转向4310
    motor_dm[0].Set_K_P(40.0f);
    motor_dm[0].Set_K_D(1.0f);
    // 底4340
    motor_dm[1].Set_K_P(120.0f);
    motor_dm[1].Set_K_D(2.0f);
    // 肘4340
    motor_dm[2].Set_K_P(120.0f);
    motor_dm[2].Set_K_D(2.0f);
    // 腕4310
    motor_dm[3].Set_K_P(80.0f);
    motor_dm[3].Set_K_D(2.0f);

    // 上电保存零点
    motor_dm[0].FDCAN_Send_Enter();
    HAL_Delay(200);
    motor_dm[1].FDCAN_Send_Enter();
    HAL_Delay(200);
    motor_dm[2].FDCAN_Send_Enter();
    HAL_Delay(200);
    motor_dm[3].FDCAN_Send_Enter();
    HAL_Delay(200);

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
    if (up_mode == MODE_NOMAL) CubicPlanner_towards.Set_Target_t(90.0f * DEG_TO_RAD, 0.0f, 1.2f);
    else if (up_mode == MODE_HIGH) CubicPlanner_towards.Set_Target_t(0.0f, 0.0f, 1.2f);
    else if (up_mode == MODE_CATCH)CubicPlanner_towards.Set_Target_t(92.0f * DEG_TO_RAD, 0.0f, 1.2f);
    else if (up_mode == MODE_PUT)CubicPlanner_towards.Set_Target_t(-8.0f * DEG_TO_RAD, 0.0f, 1.2f);
    else if (up_mode == MODE_INIT) CubicPlanner_towards.Set_Target_t(180.0f * DEG_TO_RAD, 0.0f, 1.2f);

    // =================末端长度反推手腕位置=================
    target_r = sqrtf(target_x * target_x + target_y * target_y);

    float wrist_z = target_z - cosf(CubicPlanner_towards.Get_Out_Pos()) * D3_UP;
    float wrist_r = target_r - sinf(CubicPlanner_towards.Get_Out_Pos()) * D3_UP;

    // =================大臂与小臂逆运动学解算=================
    float center_sq = wrist_z * wrist_z + wrist_r * wrist_r;
    float center = sqrtf(center_sq);

    // float max_reach = D1_2 + D2_3;
    // float min_reach = Math_Abs(D1_2 - D2_3);
    // Math_Constrain(&center, min_reach, max_reach);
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
    target_out_angle[1] = angle_upper_center + angle_center_base - 90.0f * DEG_TO_RAD;
    target_out_angle[2] = -(180.0f * DEG_TO_RAD - angle_upper_fore);
    target_out_angle[3] = -target_out_angle[1] - target_out_angle[2] - CubicPlanner_towards.Get_Out_Pos();

    Calculate_Yvntai_Angle();
    target_motor_angle[0] = -target_out_angle[0] * 2.0f;
    target_motor_angle[1] = -target_out_angle[1] * (47.0f / 25.0f);
    target_motor_angle[2] = target_out_angle[2];
    target_motor_angle[3] = target_out_angle[3];
}

void Class_YvntaiArm::Calculate_Yvntai_Angle()
{
    const float YAW_LIMIT_MAX = 0;
    const float YAW_LIMIT_MIN = -PI;

    float target_yaw = -atan2f(target_y, target_x);
    if (target_yaw > PI) target_yaw -= 2.0f * PI;
    if (target_yaw < -PI) target_yaw += 2.0f * PI;

    if (target_yaw > 0.0f)
    {
        // 如果目标点落在了死区里，判断离哪边更近
        if (target_yaw < PI / 2.0f)
        {
            target_yaw = 0.0f;
        }
        else
        {
            target_yaw = -PI;
        }
    }

    Math_Constrain(&target_yaw, YAW_LIMIT_MIN, YAW_LIMIT_MAX);
    target_out_angle[0] = target_yaw;
}

void Class_YvntaiArm::Static_Equilibrium()
{
    const float a2 = 0.355f;
    const float a3 = 0.365f;
    const float a4 = 0.23f;

    const float m2 = M1_2;
    const float m3 = M2_3;
    const float m4 = M3_UP;

    const float p2 = P1_2;
    const float p3 = P2_3;
    const float p4 = P3_UP;

    float s1 = -sinf(target_out_angle[1]);
    float s2 = -sinf(target_out_angle[1] + target_out_angle[2]);
    float s3 = -sinf(target_out_angle[1] + target_out_angle[2] + target_out_angle[3]);

    float t4 = mg_KFS * a4 * s3;
    float t3 = mg_KFS * a3 * s2 + t4;
    float t2 = mg_KFS * a2 * s1 + t3;

    // 机械臂自身重力矩
    float G4 = G * m4 * p4 * s3;
    float G3 = G * (m3 * p3 * s2 + m4 * a3 * s2) + G4;
    float G2 = G * (m2 * p2 * s1 + (m3 + m4) * a2 * s1) + G3;

    // 总力矩
    target_out_torque[0] = 0;
    target_out_torque[1] = G2;
    target_out_torque[2] = G3 * 2.7f;
    target_out_torque[3] = G4;

    if (Is_Sucked)
    {
        target_out_torque[0] = 0;
        target_out_torque[1] += t2 * 1.97f;
        target_out_torque[2] += t3 * 1.5f;
        target_out_torque[3] += t4 * 2.0f;
    }

    target_motor_torque[1] = target_out_torque[1] / -(47.0f / 25.0f);
    target_motor_torque[2] = target_out_torque[2];
    target_motor_torque[3] = target_out_torque[3];
}

void Class_YvntaiArm::Arm_Solve_FK()
{
    // 获取真实角度
    current_motor_angle[0] = motor_dm[0].Get_Now_Angle(); // 云台
    current_motor_angle[1] = motor_dm[1].Get_Now_Angle(); // 大臂
    current_motor_angle[2] = motor_dm[2].Get_Now_Angle(); // 小臂
    current_motor_angle[3] = motor_dm[3].Get_Now_Angle(); // 手腕

    current_out_angle[0] = -current_motor_angle[0] / 2.0f;
    current_out_angle[1] = -current_motor_angle[1] / (47.0f / 25.0f);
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
    Math_Constrain(&target_motor_angle[0], 0.0f, 7.0f);
    Math_Constrain(&target_motor_angle[1], -1.85f, 4.0f);
    Math_Constrain(&target_motor_angle[2], -2.0f, 0.0f);
    Math_Constrain(&target_motor_angle[3], -145.0f * DEG_TO_RAD, 145.0f * DEG_TO_RAD);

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
    CubicPlanner_angle.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);
    CubicPlanner_towards.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);

    if (is_circle_mode)
    {
        float current_angle = CubicPlanner_angle.Get_Out_Pos();
        target_x = radius * cosf(current_angle);
        target_y = -radius * sinf(current_angle);
    }
    else
    {
        target_x = CubicPlanner_x.Get_Out_Pos();
        target_y = CubicPlanner_y.Get_Out_Pos();
    }
    target_z = CubicPlanner_z.Get_Out_Pos();

    Arm_Solve_IK();
    Static_Equilibrium();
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
