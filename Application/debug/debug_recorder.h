#ifndef DEBUG_RECORDER_H
#define DEBUG_RECORDER_H

#include <stdint.h>

#include "remote_control.h"

#define DEBUG_RECORDER_MAGIC          0x54423244U
#define DEBUG_RECORDER_VERSION        1U
#define DEBUG_RECORDER_CAPACITY       512U
#define DEBUG_RECORDER_SAMPLE_SIZE    128U

enum
{
    DEBUG_SAFETY_ESTOP = 1U << 0,
    DEBUG_SAFETY_REMOTE_ERROR = 1U << 1,
    DEBUG_SAFETY_REMOTE_LOST = 1U << 2,
    DEBUG_SAFETY_COMMAND_TIMEOUT = 1U << 3,
    DEBUG_SAFETY_FEEDBACK_TIMEOUT = 1U << 4,
};

typedef struct
{
    uint32_t sequence;
    uint32_t tick_ms;
    uint32_t command_age_ms;

    int16_t rc[4];                 // 右水平、右竖直、左水平、左竖直
    int16_t switches[4];           // SWA~SWD
    int16_t knobs[2];              // VRA、VRB
    uint8_t remote_error;
    uint8_t remote_lost;
    uint16_t safety_flags;

    float body_velocity[3];        // vx、vy、wz
    float speed_ref[4];
    float speed_measure[4];
    float pid_output[4];
    float pid_integral[4];
    int16_t current[4];
    uint16_t feedback_age_ms[4];
} DebugRecorderSample_t;

typedef struct
{
    volatile uint32_t magic;
    volatile uint32_t version;
    volatile uint32_t count;
    volatile uint32_t write_index;
    volatile uint32_t total_samples;
    volatile uint32_t frozen;
    volatile uint32_t trigger_flags;
    volatile uint32_t reserved;
    DebugRecorderSample_t samples[DEBUG_RECORDER_CAPACITY];
} DebugRecorder_t;

extern DebugRecorder_t debug_recorder;

void DebugRecorder_Reset(void);
void DebugRecorder_Capture(
    const MotionCommand_t *remote,
    uint32_t tick_ms,
    uint32_t command_age_ms,
    const float body_velocity[3],
    const float speed_ref[4],
    const float speed_measure[4],
    const float pid_output[4],
    const float pid_integral[4],
    const int16_t current[4],
    const uint16_t feedback_age_ms[4],
    uint16_t safety_flags);

#endif // DEBUG_RECORDER_H
