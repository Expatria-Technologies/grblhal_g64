/*
  path_blending.c - path blending (G64) for grblHAL

  Rounds corners between lines within the tolerance set by G64 P-, using arcs that are tangent to both lines.

  Part of grblHAL plugins

  Copyright (c) 2026 Expatria Technologies

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

/*
  One line is held back until the next motion is known. If the corner between them can be blended the held line is
  shortened, the arc is output as short lines (chords), and the remainder of the next line is held.

  For a corner where the path turns by an angle phi, s = cos(phi / 2):

    arc radius                R
    trimmed from each line    d = R * tan(phi / 2)
    distance corner to arc    R * (1 - s) / s
    speed limit               v = sqrt(0.866 * a * R)

  Lines that are within the G64 Q tolerance of a single line are merged first. The corner at the end of a line that can
  still be extended is not known, so then up to two lines are held: "held" is complete, "pending" may be extended.

  0.866 leaves half of the acceleration for speed changes along the arc: 0.866^2 + 0.5^2 = 1.
*/

#include "grbl/config.h"

#if ENABLE_PATH_BLENDING

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "path_blending.h"

#include "grbl/hal.h"
#include "grbl/gcode.h"
#include "grbl/motion_control.h"
#include "grbl/planner.h"
#include "grbl/report.h"
#include "grbl/state_machine.h"
#include "grbl/stepper.h"

#if defined(KINEMATICS_API) || ENABLE_JERK_ACCELERATION
#define BLENDING_SUPPORTED 0 // Not verified, motion is passed through unchanged.
#else
#define BLENDING_SUPPORTED 1
#endif

#define NORMAL_ACCEL_RATIO      0.8660254f  // Part of the acceleration limit used for cornering.
#define TANGENTIAL_ACCEL_RATIO  0.5f        // Part of the acceleration limit used for speed changes along the arc.
#define MAX_TRIM_RATIO          0.5f        // Largest part of a line that a blend may remove from each end.
#define MAX_TOLERANCE_RATIO     0.25f       // Largest tolerance as a part of the line length, used as the tolerance for G64 without P.

typedef struct {
    bool active;
    bool blended;                   // The start has been moved by a blend.
    float start[N_AXIS];            // Start of what remains of the line.
    float end[N_AXIS];
    float unit_vec[N_AXIS];
    float length;                   // Programmed length.
    plan_line_data_t plan_data;     // Owns message and output commands.
} held_line_t;

typedef struct {
    float radius;
    float trim;                     // Length removed from each line.
    float angle;                    // Change of direction.
    float max_rate;
    float min_length;               // Shortest line that can be used without slowing down.
    uint_fast16_t chords;
} blend_t;

static bool releasing = false;
static volatile bool discard = false;   // Set on reset, may be from an interrupt context.
static float position[N_AXIS];          // End of the last motion received.
static held_line_t held = {0};          // Complete, waiting for the next line to blend with.
static held_line_t pending = {0};       // Follows the held line, more lines may be merged into it.
static float merged[PATH_BLENDING_MAX_MERGE][3]; // Programmed end points inside the pending line.
static uint_fast16_t n_merged = 0;
static struct {
    output_command_t *output_commands;
    char *message;
} carry = {0};                          // For the next motion output, from a line that had no motion left.

static mc_line_ptr mc_line_next;
static mc_arc_ptr mc_arc_next;
static on_motion_flush_ptr on_motion_flush;
static driver_reset_ptr driver_reset;
static on_report_options_ptr on_report_options;

extern void gc_output_message (void *message);

// Moves output commands and message from the plan data to the end of what is carried over to the next motion.
static void carry_add (plan_line_data_t *plan_data)
{
    if(plan_data->output_commands) {

        output_command_t *cmd = carry.output_commands;

        if(cmd == NULL)
            carry.output_commands = (output_command_t *)plan_data->output_commands;
        else {
            while(cmd->next)
                cmd = cmd->next;
            cmd->next = (output_command_t *)plan_data->output_commands;
        }
        plan_data->output_commands = NULL;
    }

    if(plan_data->message) {
        if(carry.message)
            gc_output_message(carry.message); // Outputs and frees it.
        carry.message = plan_data->message;
        plan_data->message = NULL;
    }
}

static void carry_take (plan_line_data_t *plan_data)
{
    carry_add(plan_data);

    plan_data->output_commands = carry.output_commands;
    plan_data->message = carry.message;
    carry.output_commands = NULL;
    carry.message = NULL;
}

// Drops held motion after a reset.
static void check_discard (void)
{
    if(discard) {

        discard = false;

        if(held.active) {
            held.active = false;
            carry_add(&held.plan_data);
        }

        if(pending.active) {
            pending.active = false;
            carry_add(&pending.plan_data);
        }

        carry.output_commands = gc_clear_output_commands(carry.output_commands);
        if(carry.message) {
            free(carry.message);
            carry.message = NULL;
        }
    }
}

static status_code_t output_line (float *target, plan_line_data_t *plan_data)
{
    carry_take(plan_data);

    releasing = true;
    status_code_t status = mc_line_next(target, plan_data);
    releasing = false;

    carry_add(plan_data); // Not taken by the planner if there was no motion.

    return status;
}

static status_code_t release_held (void)
{
    if(!held.active)
        return Status_Handled;

    held.active = false;

    return output_line(held.end, &held.plan_data);
}

#if BLENDING_SUPPORTED

static inline float dot (const float *a, const float *b)
{
    return a[X_AXIS] * b[X_AXIS] + a[Y_AXIS] * b[Y_AXIS] + a[Z_AXIS] * b[Z_AXIS];
}

// Lowest setting of the axes that move in either line.
static float axis_minimum (const held_line_t *a, const held_line_t *b, bool acceleration)
{
    uint_fast8_t idx = 3;
    float value = 0.0f;

    do {
        idx--;
        if(fabsf(a->unit_vec[idx]) > 1e-4f || fabsf(b->unit_vec[idx]) > 1e-4f) {
            float axis_value = acceleration ? settings.axis[idx].acceleration : 1.0f / settings.axis[idx].steps_per_mm;
            if(value == 0.0f || (acceleration ? axis_value < value : axis_value > value))
                value = axis_value;
        }
    } while(idx);

    return value;
}

// Highest speed the line can run at with overrides.
static float max_line_rate (const held_line_t *line)
{
    uint_fast8_t idx = 3;
    float rate = line->plan_data.condition.rapid_motion
                  ? INFINITY
                  : line->plan_data.feed_rate * (line->plan_data.condition.no_feed_override ? 1.0f : (float)MAX_FEED_RATE_OVERRIDE * 0.01f);

    do {
        if(line->unit_vec[--idx] != 0.0f)
            rate = fminf(rate, settings.axis[idx].max_rate / fabsf(line->unit_vec[idx]));
    } while(idx);

    return rate;
}

// Highest junction speed squared the planner allows for a change of direction, cos_half is the cosine of half the angle.
static inline float junction_speed_sqr (float acceleration, float cos_half)
{
    return cos_half > 0.999999f ? INFINITY : acceleration * settings.junction_deviation * cos_half / (1.0f - cos_half);
}

static inline float line_tolerance (const held_line_t *line)
{
    float max_tolerance = line->length * MAX_TOLERANCE_RATIO;

    return line->plan_data.path_tolerance > 0.0f ? fminf(line->plan_data.path_tolerance, max_tolerance) : max_tolerance;
}

static bool can_blend (const held_line_t *a, const held_line_t *b)
{
    planner_cond_t mask = { .target_valid = On, .target_validated = On }; // Not relevant.

    // Rapid and feed motions are not blended with each other. The rest changes only for lasers or when synchronized.
    if((a->plan_data.condition.value ^ b->plan_data.condition.value) & ~mask.value)
        return false;

    if(memcmp(&a->plan_data.overrides, &b->plan_data.overrides, sizeof(gc_override_flags_t)) ||
        a->plan_data.spindle.hal != b->plan_data.spindle.hal ||
         a->plan_data.spindle.state.value != b->plan_data.spindle.state.value)
        return false;

#if ENABLE_ACCELERATION_PROFILES
    if(a->plan_data.acceleration_factor != b->plan_data.acceleration_factor)
        return false;
#endif

    // Keep the change of laser power at the programmed point.
    return settings.mode != Mode_Laser || a->plan_data.spindle.rpm == b->plan_data.spindle.rpm;
}

// Returns false if there is nothing to gain from a blend.
static bool plan_blend (const held_line_t *a, const held_line_t *b, blend_t *blend)
{
    float cos_angle = dot(a->unit_vec, b->unit_vec);

    if(cos_angle > 0.999999f || cos_angle < -0.999f) // Straight on, or reversal.
        return false;

    float cos_half = sqrtf(0.5f * (1.0f + cos_angle)), tan_half = sqrtf((1.0f - cos_angle) / (1.0f + cos_angle));
    float acceleration = axis_minimum(a, b, true);
    float corner_speed_sqr = junction_speed_sqr(acceleration, cos_half);
    float rate = fmaxf(max_line_rate(a), max_line_rate(b));

    // The corner does not limit the speed.
    if(corner_speed_sqr >= rate * rate)
        return false;

#if ENABLE_ACCELERATION_PROFILES
    acceleration *= a->plan_data.acceleration_factor;
#endif

    float tolerance = fminf(line_tolerance(a), line_tolerance(b));

    // No need for the arc to be larger than what the speed requires.
    float max_radius = fminf(MAX_TRIM_RATIO * fminf(a->length, b->length) / tan_half,
                              rate * rate / (NORMAL_ACCEL_RATIO * acceleration));

    float corner_ratio = (1.0f - cos_half) / cos_half; // Distance from corner to arc for a radius of 1.
    float radius = fminf(tolerance / corner_ratio, max_radius);

    blend->angle = 2.0f * atanf(tan_half);

    // Chord error is limited by junction deviation too, the planner would otherwise slow down at each chord.
    float chord_error = fminf(settings.arc_tolerance, settings.junction_deviation), chords = 1.0f;
    if(chord_error < radius)
        chords = ceilf(blend->angle / (2.0f * acosf(1.0f - chord_error / radius)));

    // The planner uses directions calculated from whole steps. For short lines these are off by up to about 1 / steps radians,
    // which limits the junction speed to steps * sqrt(8 * acceleration * junction deviation). Use a margin of 50%.
    float speed = fminf(sqrtf(NORMAL_ACCEL_RATIO * acceleration * radius), a->plan_data.condition.rapid_motion
                                                                            ? rate
                                                                            : fmaxf(a->plan_data.feed_rate, b->plan_data.feed_rate));
    blend->min_length = axis_minimum(a, b, false) * fmaxf((float)PATH_BLENDING_MIN_CHORD_STEPS,
                                                           1.5f * speed / sqrtf(8.0f * axis_minimum(a, b, true) * settings.junction_deviation));
    chords = fminf(chords, blend->angle * radius / blend->min_length);
    chords = fminf(chords, (float)PATH_BLENDING_MAX_CHORDS);
    blend->chords = chords < 1.0f ? 1 : (uint_fast16_t)chords;

    // Chords are further from the corner than the arc is, reduce the radius to stay within the tolerance.
    float chord_ratio = 1.0f - cosf(blend->angle / (2.0f * (float)blend->chords));
    blend->radius = fminf(tolerance / (corner_ratio + chord_ratio), max_radius);
    blend->trim = blend->radius * tan_half;

    float speed_sqr = NORMAL_ACCEL_RATIO * acceleration * blend->radius;
    blend->max_rate = sqrtf(speed_sqr);

    // Compare with the speed for the unblended corner.
    float turn = blend->chords == 1 ? blend->angle * 0.5f : blend->angle / (float)blend->chords;

    return fminf(speed_sqr, junction_speed_sqr(axis_minimum(a, b, true), cosf(turn * 0.5f))) > corner_speed_sqr;
}

// Outputs what is left of the held line and the arc, and shortens the next line.
static status_code_t output_blend (held_line_t *next, const blend_t *blend)
{
    uint_fast8_t idx;
    status_code_t status;
    float corner[3], normal[3], target[N_AXIS];
    float cos_angle = cosf(blend->angle), sin_angle = sinf(blend->angle);
    plan_line_data_t plan_data = held.plan_data;

    plan_data.message = NULL;
    plan_data.output_commands = NULL;
    plan_data.max_rate = blend->max_rate;
    plan_data.acceleration_scale = TANGENTIAL_ACCEL_RATIO;
    plan_data.feed_rate = fmaxf(held.plan_data.feed_rate, next->plan_data.feed_rate); // As LinuxCNC does.

    memcpy(target, held.end, sizeof(target));

    for(idx = 0; idx < 3; idx++) {
        corner[idx] = held.end[idx];
        normal[idx] = (next->unit_vec[idx] - cos_angle * held.unit_vec[idx]) / sin_angle;
        target[idx] = corner[idx] - blend->trim * held.unit_vec[idx];
        next->start[idx] = corner[idx] + blend->trim * next->unit_vec[idx];
    }

    // Leave out what remains of the line if it is too short to be of use and leaving it out makes no difference to the path.
    float remainder[3];
    for(idx = 0; idx < 3; idx++)
        remainder[idx] = target[idx] - held.start[idx];

    float remaining = dot(remainder, held.unit_vec);

    if(held.blended && remaining < blend->min_length &&
        remaining * sinf(blend->angle / (2.0f * (float)blend->chords)) <= settings.arc_tolerance) {
        held.active = false;
        carry_add(&held.plan_data);
    } else {
        memcpy(held.end, target, sizeof(target));
        if((status = release_held()) != Status_Handled)
            return status;
    }

    next->blended = true;

    float start[3];
    memcpy(start, target, sizeof(start));

    for(uint_fast16_t i = 1; i <= blend->chords; i++) {

        if(i == blend->chords)
            memcpy(target, next->start, sizeof(start));
        else {
            float angle = blend->angle * (float)i / (float)blend->chords;
            float along = blend->radius * sinf(angle), across = blend->radius * (1.0f - cosf(angle));
            for(idx = 0; idx < 3; idx++)
                target[idx] = start[idx] + along * held.unit_vec[idx] + across * normal[idx];
        }

        plan_line_data_t chord_data = plan_data; // May be changed when output.
        if((status = output_line(target, &chord_data)) != Status_Handled)
            return status;
    }

    return Status_Handled;
}

// Completes the pending line, and outputs the one before it.
static status_code_t complete_pending (void)
{
    if(!pending.active)
        return Status_Handled;

    blend_t blend;
    status_code_t status;

    pending.active = false;

    if(held.active && can_blend(&held, &pending) && plan_blend(&held, &pending, &blend))
        status = output_blend(&pending, &blend);
    else
        status = release_held();

    if(status == Status_Handled) {
        held = pending;
        held.active = true;
    } else
        carry_add(&pending.plan_data); // Aborted, freed later.

    return status;
}

// Extends the pending line to the end of the next if all points between stay within the G64 Q tolerance.
static bool merge_line (const held_line_t *next)
{
    if(!pending.active || n_merged == PATH_BLENDING_MAX_MERGE || next->plan_data.condition.rapid_motion)
        return false;

    // Output commands and messages belong to the start of a line.
    if(next->plan_data.output_commands || next->plan_data.message || !can_blend(&pending, next))
        return false;

    if(next->plan_data.cam_tolerance != pending.plan_data.cam_tolerance || next->plan_data.path_tolerance != pending.plan_data.path_tolerance ||
        next->plan_data.feed_rate != pending.plan_data.feed_rate || next->plan_data.spindle.rpm != pending.plan_data.spindle.rpm ||
         next->plan_data.offset_id != pending.plan_data.offset_id)
        return false;

    uint_fast8_t idx;
    float line[3], length_sqr;

    for(idx = 0; idx < 3; idx++)
        line[idx] = next->end[idx] - pending.start[idx];

    if((length_sqr = dot(line, line)) < pending.length * pending.length) // Turning back.
        return false;

    memcpy(merged[n_merged], pending.end, sizeof(merged[0]));

    for(uint_fast16_t i = 0; i <= n_merged; i++) {

        float offset[3];

        for(idx = 0; idx < 3; idx++)
            offset[idx] = merged[i][idx] - pending.start[idx];

        float along = fminf(fmaxf(dot(offset, line) / length_sqr, 0.0f), 1.0f);

        for(idx = 0; idx < 3; idx++)
            offset[idx] -= along * line[idx];

        if(dot(offset, offset) > pending.plan_data.cam_tolerance * pending.plan_data.cam_tolerance)
            return false;
    }

    n_merged++;
    pending.length = sqrtf(length_sqr);
    memcpy(pending.end, next->end, sizeof(pending.end));
    for(idx = 0; idx < 3; idx++)
        pending.unit_vec[idx] = line[idx] / pending.length;

    return true;
}

// Get the start of the next motion. If the last motion was not output from here then the planner has it.
static void update_start_position (void)
{
    if(!held.active && !pending.active) {

        uint_fast8_t idx = N_AXIS;
        float *planned = plan_get_position();

        do {
            idx--;
            if(fabsf(position[idx] - planned[idx]) * settings.axis[idx].steps_per_mm > 1.0f)
                position[idx] = planned[idx];
        } while(idx);
    }
}

// Returns false if the motion is of a kind that is never blended.
static bool is_blendable (const float *target, const plan_line_data_t *plan_data)
{
    if(gc_state.modal.control != ControlMode_PathBlending || settings.junction_deviation <= 0.0f || state_get() == STATE_CHECK_MODE)
        return false;

    if(plan_data->condition.exact_stop || plan_data->condition.units_per_rev || plan_data->condition.jog_motion ||
        plan_data->condition.system_motion || plan_data->spindle.state.synchronized || plan_data->spindle.css)
        return false;

    for(uint_fast8_t idx = 3; idx < N_AXIS; idx++) {
        if(fabsf(target[idx] - position[idx]) * settings.axis[idx].steps_per_mm >= 0.5f)
            return false;
    }

    return true;
}

#endif // BLENDING_SUPPORTED

// Outputs all motion that is held back.
static status_code_t release_all (void)
{
#if BLENDING_SUPPORTED
    status_code_t status;

    if((status = complete_pending()) != Status_Handled)
        return status;
#endif

    return release_held();
}

static status_code_t pass_through (float *target, plan_line_data_t *plan_data)
{
    status_code_t status;

    if((status = release_all()) == Status_Handled) {
        memcpy(position, target, sizeof(position));
        status = output_line(target, plan_data);
        // The parser keeps what could not be used.
        plan_data->output_commands = carry.output_commands;
        plan_data->message = carry.message;
        carry.output_commands = NULL;
        carry.message = NULL;
    }

    return status;
}

static status_code_t blend_line (float *target, plan_line_data_t *plan_data)
{
    check_discard();

#if BLENDING_SUPPORTED

    update_start_position();

    if(!is_blendable(target, plan_data))
        return pass_through(target, plan_data);

    uint_fast8_t idx = 3;
    held_line_t next = { .active = true };

    do {
        idx--;
        next.unit_vec[idx] = target[idx] - position[idx];
    } while(idx);

    next.length = sqrtf(dot(next.unit_vec, next.unit_vec));

    // Repeated points should not interrupt the path.
    if(next.length == 0.0f && pending.active && plan_data->output_commands == NULL && plan_data->message == NULL &&
        plan_data->spindle.rpm == pending.plan_data.spindle.rpm)
        return Status_Handled;

    // Leave the alarm for motion outside of the machine limits to the core.
    if(next.length == 0.0f || !(plan_data->condition.target_validated
                                 ? plan_data->condition.target_valid
                                 : grbl.check_travel_limits(target, sys.soft_limits, true, &sys.work_envelope)))
        return pass_through(target, plan_data);

    idx = 3;
    do {
        next.unit_vec[--idx] /= next.length;
    } while(idx);

    memcpy(next.start, position, sizeof(position));
    memcpy(next.end, target, sizeof(position));

    next.plan_data = *plan_data;
    next.plan_data.condition.target_valid = next.plan_data.condition.target_validated = On;

    // Inverse time feed rate is for the complete line.
    if(next.plan_data.condition.inverse_time) {
        next.plan_data.condition.inverse_time = Off;
        next.plan_data.feed_rate *= next.length;
    }

    if(merge_line(&next)) {
        memcpy(position, target, sizeof(position));
        return Status_Handled;
    }

    // Too short to have a direction.
    if(next.length * settings.axis[X_AXIS].steps_per_mm < 1.0f)
        return pass_through(target, plan_data);

    status_code_t status;

    if((status = complete_pending()) != Status_Handled)
        return status;

    memcpy(position, target, sizeof(position));
    plan_data->message = NULL;
    plan_data->output_commands = NULL;

    pending = next;
    n_merged = 0;

    return pending.plan_data.cam_tolerance > 0.0f && !pending.plan_data.condition.rapid_motion ? Status_Handled : complete_pending();

#else
    return pass_through(target, plan_data);
#endif
}

#if BLENDING_SUPPORTED

// Returns the angle of the arc, positive in the direction of motion.
static float arc_angle (const float *target, const float *start, const float *offset, plane_t plane, int32_t turns)
{
    float r0x = -offset[plane.axis_0], r0y = -offset[plane.axis_1];
    float r1x = target[plane.axis_0] - start[plane.axis_0] + r0x, r1y = target[plane.axis_1] - start[plane.axis_1] + r0y;
    float angle = atan2f(r0x * r1y - r0y * r1x, r0x * r1x + r0y * r1y);

    if(turns < 0)
        angle = -angle;

    return angle <= 1e-4f ? angle + 2.0f * (float)M_PI : angle; // No angle is a full circle.
}

// Outputs the arc as lines if this is allowed by the tolerances. Returns false if not.
static bool arc_to_lines (float *target, plan_line_data_t *plan_data, const float *start, const float *offset, float radius,
                           plane_t plane, int32_t turns, status_code_t *status)
{
    if(turns != 1 && turns != -1)
        return false;

    update_start_position();

    if(!is_blendable(target, plan_data))
        return false;

    float angle = arc_angle(target, start, offset, plane, turns);

    // A single line if mc_arc() would do the same.
    if(2.0f * radius <= settings.arc_tolerance ||
        0.5f * angle * radius < 2.0f * sqrtf(settings.arc_tolerance * (2.0f * radius - settings.arc_tolerance))) {
        *status = blend_line(target, plan_data);
        return true;
    }

    // Two lines for a shallow arc in the XY plane, for merging. As LinuxCNC does.
    if(plane.axis_linear != Z_AXIS || radius * (1.0f - cosf(0.5f * angle)) >= plan_data->cam_tolerance)
        return false;

    float middle[N_AXIS], half = turns < 0 ? -0.5f * angle : 0.5f * angle, cos_half = cosf(half), sin_half = sinf(half);
    float rx = -offset[plane.axis_0], ry = -offset[plane.axis_1];

    memcpy(middle, target, sizeof(middle));
    middle[plane.axis_0] = start[plane.axis_0] - rx + rx * cos_half - ry * sin_half;
    middle[plane.axis_1] = start[plane.axis_1] - ry + rx * sin_half + ry * cos_half;
    middle[plane.axis_linear] = 0.5f * (start[plane.axis_linear] + target[plane.axis_linear]);

    if(plan_data->condition.inverse_time)
        plan_data->feed_rate *= 2.0f; // Each line takes half the time.

    if((*status = blend_line(middle, plan_data)) == Status_Handled)
        *status = blend_line(target, plan_data);

    return true;
}

#endif

static status_code_t blend_arc (float *target, plan_line_data_t *plan_data, float *start, float *offset, float radius, plane_t plane, int32_t turns)
{
    status_code_t status;

    check_discard();

#if BLENDING_SUPPORTED

    if(arc_to_lines(target, plan_data, start, offset, radius, plane, turns, &status))
        return status;

#endif

    if((status = release_all()) == Status_Handled) {

        memcpy(position, target, sizeof(position));
        carry_take(plan_data);

        releasing = true;
        status = mc_arc_next(target, plan_data, start, offset, radius, plane, turns);
        releasing = false;
    }

    return status;
}

#if BLENDING_SUPPORTED

// Returns true when what is left in the planner buffer is only just enough to not have to slow down because of the held line.
static bool is_running_out (void)
{
    plan_block_t *block = plan_get_current_block(), *last = plan_get_recent_block();

    if(block == NULL)
        return true;

    float rate = st_get_realtime_rate();
    float needed = rate * rate / (2.0f * block->acceleration) +
                    rate * (float)(SEGMENT_BUFFER_SIZE - 1) / ((float)ACCELERATION_TICKS_PER_SECOND * 60.0f);
    float queued = block->millimeters;

    while(block != last && queued <= needed) {
        block = block->next;
        queued += block->millimeters;
    }

    return queued <= needed;
}

#endif

static void onMotionFlush (motion_flush_t reason)
{
    if(on_motion_flush)
        on_motion_flush(reason);

    if(!releasing) {

        check_discard();

        if(reason != MotionFlush_InputIdle)
            release_all();
#if BLENDING_SUPPORTED
        else {
            // The held line first, this may be enough.
            if(pending.active && is_running_out())
                complete_pending();
            if(held.active && is_running_out())
                release_held();
        }
#endif
    }
}

static void onDriverReset (void)
{
    discard = true;
    driver_reset();
}

static void onReportOptions (bool newopt)
{
    on_report_options(newopt);

    if(!newopt)
        report_plugin("Path blending", PATH_BLENDING_VERSION);
}

void path_blending_init (void)
{
    mc_line_next = grbl.mc_line;
    grbl.mc_line = blend_line;

    mc_arc_next = grbl.mc_arc;
    grbl.mc_arc = blend_arc;

    on_motion_flush = grbl.on_motion_flush;
    grbl.on_motion_flush = onMotionFlush;

    driver_reset = hal.driver_reset;
    hal.driver_reset = onDriverReset;

    on_report_options = grbl.on_report_options;
    grbl.on_report_options = onReportOptions;
}

#endif // ENABLE_PATH_BLENDING
