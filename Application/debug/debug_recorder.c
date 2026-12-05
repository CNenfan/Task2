#include "debug_recorder.h"

#include <string.h>

_Static_assert(sizeof(DebugRecorderSample_t) == DEBUG_RECORDER_SAMPLE_SIZE,
               "Debug recorder sample layout changed");

DebugRecorder_t debug_recorder;

static uint16_t armed_samples;

void DebugRecorder_Reset(void)
{
    debug_recorder.magic = DEBUG_RECORDER_MAGIC;
    debug_recorder.version = DEBUG_RECORDER_VERSION;
    debug_recorder.count = 0U;
    debug_recorder.write_index = 0U;
    debug_recorder.total_samples = 0U;
    debug_recorder.frozen = 0U;
    debug_recorder.trigger_flags = 0U;
    debug_recorder.reserved = 0U;
    armed_samples = 0U;
}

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
    uint16_t safety_flags)
{
    if (debug_recorder.frozen != 0U)
    {
        return;
    }

    DebugRecorderSample_t *sample =
        &debug_recorder.samples[debug_recorder.write_index];

    sample->sequence = debug_recorder.total_samples + 1U;
    sample->tick_ms = tick_ms;
    sample->command_age_ms = command_age_ms;

    sample->rc[0] = remote->rocker_r_;
    sample->rc[1] = remote->rocker_r1;
    sample->rc[2] = remote->rocker_l_;
    sample->rc[3] = remote->rocker_l1;
    sample->switches[0] = remote->SWA;
    sample->switches[1] = remote->SWB;
    sample->switches[2] = remote->SWC;
    sample->switches[3] = remote->SWD;
    sample->knobs[0] = remote->VRA;
    sample->knobs[1] = remote->VRB;
    sample->remote_error = remote->error_protect;
    sample->remote_lost = remote->byte_lose;
    sample->safety_flags = safety_flags;

    memcpy(sample->body_velocity, body_velocity,
           sizeof(sample->body_velocity));
    memcpy(sample->speed_ref, speed_ref, sizeof(sample->speed_ref));
    memcpy(sample->speed_measure, speed_measure,
           sizeof(sample->speed_measure));
    memcpy(sample->pid_output, pid_output, sizeof(sample->pid_output));
    memcpy(sample->pid_integral, pid_integral,
           sizeof(sample->pid_integral));
    memcpy(sample->current, current, sizeof(sample->current));
    memcpy(sample->feedback_age_ms, feedback_age_ms,
           sizeof(sample->feedback_age_ms));

    debug_recorder.write_index =
        (debug_recorder.write_index + 1U) % DEBUG_RECORDER_CAPACITY;
    if (debug_recorder.count < DEBUG_RECORDER_CAPACITY)
    {
        debug_recorder.count++;
    }
    debug_recorder.total_samples++;

    if (safety_flags == 0U)
    {
        if (armed_samples < 50U)
        {
            armed_samples++;
        }
    }
    else if (armed_samples >= 30U)
    {
        debug_recorder.frozen = 1U;
        debug_recorder.trigger_flags = safety_flags;
    }
}
