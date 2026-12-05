#ifndef _REMOTE_CONTROL_H_
#define _REMOTE_CONTROL_H_

#include "main.h"
#include "cmsis_os.h"

typedef struct
{
    int16_t rocker_l_; // 左水平
    int16_t rocker_l1; // 左竖直
    int16_t rocker_r_; // 右水平
    int16_t rocker_r1; // 右竖直

    int16_t SWA;       // 开关A
    int16_t SWB;       // 开关B
    int16_t SWC;       // 开关C
    int16_t SWD;       // 开关D

    int16_t VRA;       // 旋钮A
    int16_t VRB;       // 旋钮B

    uint8_t error_protect; //故障保护激活位
    uint8_t byte_lose;     //真丢失标志位
} MotionCommand_t;

void RemoteControlInit(osMessageQueueId_t motionCommandQueueHandle_);

#endif // _REMOTE_CONTROL_H_