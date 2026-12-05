#include "cmsis_os.h"
#include "chassisControl.h"
#include "remote_control.h"
#include "queue.h"
#include "pid.h"
#include "main.h"
#include "dji_motor.h"
#include "debug_recorder.h"

#define PI                     3.1415926f

// 底盘类型
#define CHASSIS_TYPE_MECANUM   0
#define CHASSIS_TYPE_OMNI      1

#ifndef CHASSIS_TYPE
#define CHASSIS_TYPE           CHASSIS_TYPE_MECANUM
#endif

// 麦轮机械参数
// 底盘旋转中心到轮组投影点的纵向距离
#define MECANUM_HALF_LENGTH_M    0.22f
// 底盘旋转中心到轮组投影点的横向距离
#define MECANUM_HALF_WIDTH_M     0.18f
// 麦轮半径
#define MECANUM_WHEEL_RADIUS_M   0.076f
// 全向轮接触点到车辆中心的距离
#define OMNI_WHEEL_DISTANCE_M    0.28f

// 遥控器通道与速度上限
// 最大通道值
#define RC_STICK_MAX             800   //我不记得是784还是多少了
// 死区
#define RC_DEADZONE              50
// 遥控器打满时底盘允许的最大前进速度
#define CHASSIS_MAX_VX_MPS       1.0f
// 遥控器打满时底盘允许的最大横移速度
#define CHASSIS_MAX_VY_MPS       0.8f
// 遥控器打满时底盘允许的最大旋转角速度
#define CHASSIS_MAX_WZ_RADPS     (120.0f * PI / 180.0f)

// 四个轮子的目标角速度上限
#define WHEEL_MAX_RADPS          80.0f
// 限制 CAN 电流
#define MOTOR_CURRENT_LIMIT      10000
// 定义从 0 增加到最大电流大约需要的时间
#define MOTOR_CURRENT_RAMP_MS    100.0f
// 电流命令的单次最大变化量
#define MOTOR_CURRENT_SLEW_STEP  ((float)MOTOR_CURRENT_LIMIT / MOTOR_CURRENT_RAMP_MS)
// 积分项的绝对值上限
#define MOTOR_INTEGRAL_LIMIT     ((float)MOTOR_CURRENT_LIMIT * 0.5f)
// 任一电机反馈超时则停止全部电机
#define MOTOR_FEEDBACK_TIMEOUT_MS 30

// +1正轮 -1反轮
static const float wheel_direction_sign[4] = {-1.0f, 1.0f, 1.0f, -1.0f};

static MotionCommand_t motionCommand;
static uint32_t last_motion_command_tick;
static float last_current_command[4];

static PIDInstance speed_PID[4];
static PIDInstance angle_PID[4];

// static float angle_ref[4];
static float angle_measure[4];
// static float angle_output[4];
static float speed_ref[4];
static float speed_measure[4];
static float speed_output[4];

void chassisControlInit()
{
    MotorInit();
    DebugRecorder_Reset();

    PID_Init_Config_s speed_pid_config = {
        // 原参数基于 deg/s；内部使用 rad/s 时做单位换算。
        .Kp = 1.4f * (180.0f / PI),
        .Ki = 10.0f * (180.0f / PI),
        .Kd = 0.0f,
        .MaxOut = (float)MOTOR_CURRENT_LIMIT,
        .IntegralLimit = MOTOR_INTEGRAL_LIMIT
    };

    PID_Init_Config_s angle_pid_config = {
        .Kp = 90.0f,             // 90.0
        .Ki = 0.0f,             // 0.0
        .Kd = 2.0f,             // 2.0
        .MaxOut = 3000.0f,
        .IntegralLimit = 0.0f
    };

    for(int i = 0; i < 4; i++)
    {
        PIDInit(&speed_PID[i], &speed_pid_config, 0.001f); // 1ms采样时间
        PIDInit(&angle_PID[i], &angle_pid_config, 0.001f); // 1ms采样时间
    }
}


// 将遥控器原始通道值转换为 [-1, 1]。
static float RemoteControl_Normalize(int16_t raw)
{
    if (raw > -RC_DEADZONE && raw < RC_DEADZONE)
    {
        return 0.0f;
    }

    float value = (float)raw / RC_STICK_MAX;

    if (value > 1.0f)
    {
        value = 1.0f;
    }
    else if (value < -1.0f)
    {
        value = -1.0f;
    }

    return value;
}


// 处理遥控器新指令
void chassisControl_HandleMotionCommand(MotionCommand_t *motionCommand_)
{
    motionCommand = *motionCommand_;
    // 又到了你AI大人最喜欢的osKernelGetTickCount环节
    last_motion_command_tick = osKernelGetTickCount();

    // 非正档为急停，清除上一轮运动状态。
    if (motionCommand.SWA <= 0)
    {
        for(int i = 0; i < 4; i++)
        {
            PIDClear(&speed_PID[i]);
            PIDClear(&angle_PID[i]);
        }
    }
}

void chassisControl_Update()
{
    int16_t current_command[4] = {0, 0, 0, 0};
    // 每个电机距离最近一次收到 CAN 反馈已经过去的时间
    uint16_t feedback_age_ms[4] = {0xFFFFU, 0xFFFFU, 0xFFFFU, 0xFFFFU};
    uint32_t now_tick = osKernelGetTickCount();

    // osKernelGetTickFreq() 返回 FreeRTOS 内核每秒产生多少个系统节拍（tick），单位是 Hz
    // 这里的内核节拍频率为 1000 Hz，则每个节拍间隔为 1 ms
    // 所以此处的command_timeout_ticks为 100 ms
    // 计算遥控运动指令的失效时间，超时后只取消动力
    uint32_t command_timeout_ticks = osKernelGetTickFreq() / 10;

    // 字面意思，计算距离上次收到遥控器运动指令已经过去的时间 （单位分别是tick和毫秒）
    uint32_t command_age = now_tick - last_motion_command_tick;
    // uint32_t command_age_ms = (command_age * 1000) / osKernelGetTickFreq();

    /* 每轮都记录反馈时刻，用于区分“反馈为零”和“根本没有反馈”。 */
    for (int i = 0; i < 4; i++)
    {
        volatile DJI_Motor_Measure_s *measure = GetMotorMeasure((uint8_t)i);

        angle_measure[i] = (float)measure->total_angle;
                                                                            // 把 RPM 转换为 rad/s
        speed_measure[i] = (float)measure->speed_rpm / M3508_REDUCTION_RATIO * (2.0f * PI / 60.0f) * wheel_direction_sign[i];

        // 排障的代码，检测反馈是否超时
        if (measure->last_update_tick != 0)
        {
            // 计算反馈延迟时间（毫秒）
            uint32_t age = HAL_GetTick() - measure->last_update_tick;
            feedback_age_ms[i] = age > 0xFFFFU ? 0xFFFFU : (uint16_t)age;
        }
    }

    // 由AI修改的安全Debug代码
    uint16_t safety_flags = 0U;

    if (motionCommand.SWA <= 0)
    {
        safety_flags |= DEBUG_SAFETY_ESTOP;
    }
    if (motionCommand.error_protect != 0U)
    {
        safety_flags |= DEBUG_SAFETY_REMOTE_ERROR;  // 定义在remote_control.h中 遥控器报错
    }
    if (motionCommand.byte_lose != 0U)
    {
        safety_flags |= DEBUG_SAFETY_REMOTE_LOST;
    }
    if (command_age > command_timeout_ticks)
    {
        safety_flags |= DEBUG_SAFETY_COMMAND_TIMEOUT;
    }
    for (int i = 0; i < 4; i++)
    {
        if (feedback_age_ms[i] > MOTOR_FEEDBACK_TIMEOUT_MS)
        {
            safety_flags |= DEBUG_SAFETY_FEEDBACK_TIMEOUT;
            break;
        }
    }

    /*
     * 步骤 1：安全判断。
     * SWA 处于急停位置、接收机报错、掉线或超过 100 ms 未更新时，持续发送零电流
     */
    if (safety_flags != 0)
    {
        // const float zero_velocity[3] = {0.0f, 0.0f, 0.0f};
        // const float zero_speed[4] = {0.0f, 0.0f, 0.0f, 0.0f};

        for (int i = 0; i < 4; i++)
        {
            PIDClear(&speed_PID[i]);
            PIDClear(&angle_PID[i]);
            last_current_command[i] = 0.0f;
        }
        /*DebugRecorder_Capture(
            &motionCommand, now_tick, command_age_ms,
            zero_velocity, zero_speed, speed_measure,
            zero_speed, zero_speed, current_command,
            feedback_age_ms, safety_flags);
        */
        MotorCurrentSend(current_command);
        return;
    }

    /*
     * 步骤 2：读取遥控通道并归一化。
     * 当前映射：
     *   右摇杆竖直 -> vx
     *   右摇杆水平 -> vy (取负号使向右推对应车身 y 负方向)
     *   左摇杆水平 -> wz
     */
    float vx_axis = RemoteControl_Normalize(motionCommand.rocker_r1);
    float vy_axis = -RemoteControl_Normalize(motionCommand.rocker_r_);
    float wz_axis = RemoteControl_Normalize(motionCommand.rocker_l_);

    /*
     * 步骤 3：转换为底盘物理速度。
     * vx、vy 单位 m/s，wz 单位 rad/s。
     */
    float vx = vx_axis * CHASSIS_MAX_VX_MPS;
    float vy = vy_axis * CHASSIS_MAX_VY_MPS;
    float wz = wz_axis * CHASSIS_MAX_WZ_RADPS;
    // float body_velocity[3] = {vx, vy, wz};

    /*
     * 步骤 4、5：根据编译开关选择底盘运动学逆解。
     * 两种公式的输出都是四个轮组的线速度，单位 m/s。
     */
    float wheel_linear_speed[4] = {0.0f, 0.0f, 0.0f, 0.0f};

#if CHASSIS_TYPE == CHASSIS_TYPE_MECANUM
    /*
     * 麦轮轮组坐标：
     *   0: ( a,  b)
     *   1: (-a,  b)
     *   2: (-a, -b)
     *   3: ( a, -b)
     */
    float rotation = wz * (MECANUM_HALF_LENGTH_M + MECANUM_HALF_WIDTH_M);

    /*
     * 矩形麦轮逆解公式：
     * 根据实车轮系方向标定：
     *   v0 = -vx + vy + rotation
     *   v1 = -vx - vy - rotation
     *   v2 =  vx + vy - rotation
     *   v3 =  vx - vy + rotation
     */
    wheel_linear_speed[0] = -vx + vy + rotation;
    wheel_linear_speed[1] = -vx - vy - rotation;
    wheel_linear_speed[2] =  vx + vy - rotation;
    wheel_linear_speed[3] =  vx - vy + rotation;

#elif CHASSIS_TYPE == CHASSIS_TYPE_OMNI
    /*
     * 正方形全向轮布局：
     *   0:  45°   1: 135°
     *   2: 225°   3: 315°
     *
     * q = sqrt(2) / 2
     * 公共自转线速度项为 wz * r。
     */
    const float q = 0.70710678f;
    float rotation = wz * OMNI_WHEEL_DISTANCE_M;

    /*
     * 课程总结中的正方形全向轮逆解公式：
     *   v0 = -q*vx + q*vy + rotation
     *   v1 = -q*vx - q*vy + rotation
     *   v2 =  q*vx - q*vy + rotation
     *   v3 =  q*vx + q*vy + rotation
     */
    wheel_linear_speed[0] = -q * vx + q * vy + rotation;
    wheel_linear_speed[1] = -q * vx - q * vy + rotation;
    wheel_linear_speed[2] =  q * vx - q * vy + rotation;
    wheel_linear_speed[3] =  q * vx + q * vy + rotation;

#else
#error "CHASSIS_TYPE must be CHASSIS_TYPE_MECANUM or CHASSIS_TYPE_OMNI"
#endif

    /*
     * 步骤 6：轮组线速度除以轮半径，得到轮向电机目标角速度 （单位：rad/s）
     */
    // 记录最大速度，用于整体速度限幅
    float max_wheel_ref = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        speed_ref[i] = wheel_linear_speed[i] / MECANUM_WHEEL_RADIUS_M;

        if ((speed_ref[i] > 0.0f ? speed_ref[i] : -speed_ref[i]) > max_wheel_ref)
        {
            max_wheel_ref = (speed_ref[i] > 0.0f ? speed_ref[i] : -speed_ref[i]);
        }
    }

    /*
     * 步骤 7：若某个轮超过上限，四轮统一乘相同比例。
     * 不能只限制单个轮子，否则会破坏四个轮子的速度关系。
     */
    if (max_wheel_ref > WHEEL_MAX_RADPS)
    {
        float scale = WHEEL_MAX_RADPS / max_wheel_ref;
        for (int i = 0; i < 4; i++)
        {
            speed_ref[i] *= scale;
        }
    }

    /*
     * 步骤 8：四轮速度 PID。
     * 麦轮驱动轮只计算速度环。
     */
    for (int i = 0; i < 4; i++)
    {
        speed_output[i] = PIDCalculate(&speed_PID[i], speed_measure[i], speed_ref[i]);
    }

    /*
     * 步骤 9：PID 输出转换为官方 CAN 电流整数。
     * wheel_direction_sign 同时用于反馈归一化和输出方向修正。
     * 然后有最大电流的判断
     */
    for (int i = 0; i < 4; i++)
    {
        float final_current = speed_output[i] * wheel_direction_sign[i];
        if (final_current > (float)MOTOR_CURRENT_LIMIT)
        {
            final_current = (float)MOTOR_CURRENT_LIMIT;
        }
        else if (final_current < -(float)MOTOR_CURRENT_LIMIT)
        {
            final_current = -(float)MOTOR_CURRENT_LIMIT;
        }
        float delta = final_current - last_current_command[i];
        if (delta > MOTOR_CURRENT_SLEW_STEP)
        {
            delta = MOTOR_CURRENT_SLEW_STEP;
        }
        else if (delta < -MOTOR_CURRENT_SLEW_STEP)
        {
            delta = -MOTOR_CURRENT_SLEW_STEP;
        }

        last_current_command[i] += delta;
        current_command[i] = (int16_t)last_current_command[i];
    }

    // float pid_integral[4];
    // for (int i = 0; i < 4; i++)
    // {
    //     pid_integral[i] = speed_PID[i].Iout;
    // }

    /*DebugRecorder_Capture(
        &motionCommand, now_tick, command_age_ms,
        body_velocity, speed_ref, speed_measure,
        speed_output, pid_integral, current_command,
        feedback_age_ms, 0U);
*/
    /* 步骤 10：发送电流 */
    MotorCurrentSend(current_command);
}
