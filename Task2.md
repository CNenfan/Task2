遥控器数据
    → motionCommandQueue
    → ChassisControlTask

CAN 反馈 ISR
    → dji_motor.c 内部反馈状态
    → ChassisControlTask

ChassisControlTask
    → 运动学逆解
    → 四轮 PID
    → 电流限幅
    → dji_motor.c 一次发送四路 CAN 电流