#ifndef _CHASSIS_CONTROL_H
#define _CHASSIS_CONTROL_H

#include "cmsis_os.h"
#include "queue.h"
#include "remote_control.h"


void chassisControlInit();
void chassisControl_HandleMotionCommand(MotionCommand_t *motionCommand_);
void chassisControl_Update();
#endif // _CHASSIS_CONTROL_H