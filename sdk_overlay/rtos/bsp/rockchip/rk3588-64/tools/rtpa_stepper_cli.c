/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Linux CLI for the RK3588 AMP RT-Thread MKS CAN motor RTPA ABI.
 */

#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rtpa_motor.h"

#define MOTOR_ALL UINT32_MAX
#define DEFAULT_MOTION_TIMEOUT_MS 30000U

static void usage(const char *prog)
{
    fprintf(stderr, "usage:\n");
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] status [--json]\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] move-rel turntable --mdeg <value> [--rpm <rpm>] [--timeout-ms <ms>]\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] move-abs turntable --mdeg <value> [--rpm <rpm>] [--timeout-ms <ms>]\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] move-rel linear --um <value> [--rpm <rpm>] [--timeout-ms <ms>]\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] move-abs linear --um <value> [--rpm <rpm>] [--timeout-ms <ms>]\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] move-rel <motor> --counts <value> [--rpm <rpm>] [--timeout-ms <ms>]\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] move-abs <motor> --counts <value> [--rpm <rpm>] [--timeout-ms <ms>]\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] home <motor> [--current-ma <ma>] [--offset-counts <counts>] [--timeout-ms <ms>]\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] set-zero <motor>\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] read-pos <motor>\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] enable <motor>\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] disable <motor>\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] stop [motor|all]\n", prog);
    fprintf(stderr, "  %s [--bitrate <500000|1000000>] [--calibration-json <path>] clear-error\n", prog);
}

static int parse_u32(const char *text, uint32_t *out)
{
    char *end = NULL;
    unsigned long value;

    errno = 0;
    value = strtoul(text, &end, 0);
    if ((errno != 0) || (end == text) || (*end != '\0') || (value > UINT32_MAX))
    {
        return -1;
    }

    *out = (uint32_t)value;
    return 0;
}

static int parse_i32(const char *text, int32_t *out)
{
    char *end = NULL;
    long value;

    errno = 0;
    value = strtol(text, &end, 0);
    if ((errno != 0) || (end == text) || (*end != '\0') ||
        (value < INT32_MIN) || (value > INT32_MAX))
    {
        return -1;
    }

    *out = (int32_t)value;
    return 0;
}

static int parse_i64(const char *text, int64_t *out)
{
    char *end = NULL;
    long long value;

    errno = 0;
    value = strtoll(text, &end, 0);
    if ((errno != 0) || (end == text) || (*end != '\0'))
    {
        return -1;
    }

    *out = (int64_t)value;
    return 0;
}

static int motor_from_text(const char *text, uint32_t *motor)
{
    if (strcmp(text, "turntable") == 0)
    {
        *motor = RTPA_STEPPER_MOTOR_TURNTABLE;
        return 0;
    }
    if (strcmp(text, "linear") == 0)
    {
        *motor = RTPA_STEPPER_MOTOR_LINEAR;
        return 0;
    }
    if (strcmp(text, "all") == 0)
    {
        *motor = MOTOR_ALL;
        return 0;
    }

    return parse_u32(text, motor);
}

static void print_motor_text(const struct rtpa_stepper_motor_status *m)
{
    printf("motor%" PRIu32
           ": transport=%" PRIu32
           " node=%" PRIu32
           " can=%" PRIu32
           " moving=%" PRIu32
           " in_position=%" PRIu32
           " enabled=%" PRIu32
           " zero=%" PRIu32
           " homing=%" PRIu32
           " actual_counts=%" PRId64
           " target_counts=%" PRId64
           " actual_mdeg=%" PRId32
           " actual_um=%" PRId32
           " last_result=%" PRIu32
           " last_error=%" PRIu32
           " can_error_count=%" PRIu32
           " move_count=%" PRIu32 "\n",
           m->motor,
           m->transport,
           m->node_id,
           m->can_bitrate,
           m->is_moving,
           m->in_position,
           m->enabled,
           m->zero_valid,
           m->homing,
           m->actual_position_counts,
           m->target_position_counts,
           m->actual_mdeg,
           m->actual_linear_um,
           m->last_result,
           m->last_error,
           m->can_error_count,
           m->move_count);
}

static void print_status_text(const struct rtpa_motor_status_snapshot *status)
{
    uint32_t i;

    printf("motor: heartbeat=%" PRIu32
           " last_seq=%" PRIu32
           " last_ack=%" PRIu32
           " last_result=%" PRIu32
           " last_error=%" PRIu32 "\n",
           status->heartbeat,
           status->last_seq,
           status->last_ack,
           status->last_result,
           status->last_error);
    for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
    {
        print_motor_text(&status->motors[i]);
    }
}

static void print_status_json(const struct rtpa_motor_status_snapshot *status)
{
    uint32_t i;

    printf("{\"heartbeat\":%" PRIu32
           ",\"last_seq\":%" PRIu32
           ",\"last_ack\":%" PRIu32
           ",\"last_result\":%" PRIu32
           ",\"last_error\":%" PRIu32
           ",\"motors\":[",
           status->heartbeat,
           status->last_seq,
           status->last_ack,
           status->last_result,
           status->last_error);

    for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
    {
        const struct rtpa_stepper_motor_status *m = &status->motors[i];
        printf("%s{\"motor\":%" PRIu32
               ",\"transport\":%" PRIu32
               ",\"node_id\":%" PRIu32
               ",\"can_bitrate\":%" PRIu32
               ",\"is_moving\":%" PRIu32
               ",\"in_position\":%" PRIu32
               ",\"enabled\":%" PRIu32
               ",\"zero_valid\":%" PRIu32
               ",\"homing\":%" PRIu32
               ",\"actual_position_counts\":%" PRId64
               ",\"target_position_counts\":%" PRId64
               ",\"actual_mdeg\":%" PRId32
               ",\"actual_linear_um\":%" PRId32
               ",\"last_result\":%" PRIu32
               ",\"last_error\":%" PRIu32
               ",\"can_error_count\":%" PRIu32
               ",\"move_count\":%" PRIu32 "}",
               (i == 0U) ? "" : ",",
               m->motor,
               m->transport,
               m->node_id,
               m->can_bitrate,
               m->is_moving,
               m->in_position,
               m->enabled,
               m->zero_valid,
               m->homing,
               m->actual_position_counts,
               m->target_position_counts,
               m->actual_mdeg,
               m->actual_linear_um,
               m->last_result,
               m->last_error,
               m->can_error_count,
               m->move_count);
    }

    printf("]}\n");
}

static int parse_move_options(int argc, char **argv, int start,
                              int32_t *mdeg, int32_t *um, int64_t *counts,
                              bool *has_mdeg, bool *has_um, bool *has_counts,
                              uint32_t *rpm, uint32_t *timeout_ms)
{
    int i;

    for (i = start; i < argc; i++)
    {
        if ((strcmp(argv[i], "--mdeg") == 0) && ((i + 1) < argc))
        {
            if (parse_i32(argv[++i], mdeg) != 0)
            {
                return -1;
            }
            *has_mdeg = true;
        }
        else if ((strcmp(argv[i], "--um") == 0) && ((i + 1) < argc))
        {
            if (parse_i32(argv[++i], um) != 0)
            {
                return -1;
            }
            *has_um = true;
        }
        else if ((strcmp(argv[i], "--counts") == 0) && ((i + 1) < argc))
        {
            if (parse_i64(argv[++i], counts) != 0)
            {
                return -1;
            }
            *has_counts = true;
        }
        else if ((strcmp(argv[i], "--rpm") == 0) && ((i + 1) < argc))
        {
            if (parse_u32(argv[++i], rpm) != 0)
            {
                return -1;
            }
        }
        else if ((strcmp(argv[i], "--timeout-ms") == 0) && ((i + 1) < argc))
        {
            if (parse_u32(argv[++i], timeout_ms) != 0)
            {
                return -1;
            }
        }
        else
        {
            return -1;
        }
    }

    return 0;
}

static int run_move(struct rtpa_motor_context *ctx, bool absolute, int argc, char **argv)
{
    uint32_t motor;
    int32_t mdeg = 0;
    int32_t um = 0;
    int64_t counts = 0;
    uint32_t rpm = 0;
    uint32_t timeout_ms = DEFAULT_MOTION_TIMEOUT_MS;
    bool has_mdeg = false;
    bool has_um = false;
    bool has_counts = false;

    if ((argc < 4) || (motor_from_text(argv[2], &motor) != 0))
    {
        return -1;
    }

    if (parse_move_options(argc, argv, 3, &mdeg, &um, &counts,
                           &has_mdeg, &has_um, &has_counts,
                           &rpm, &timeout_ms) != 0)
    {
        return -1;
    }

    if (has_counts)
    {
        return absolute ?
               rtpa_motor_move_abs_counts(ctx, motor, counts, rpm, timeout_ms) :
               rtpa_motor_move_rel_counts(ctx, motor, counts, rpm, timeout_ms);
    }
    if (has_mdeg)
    {
        return absolute ?
               rtpa_motor_move_abs_angle_mdeg(ctx, motor, mdeg, rpm, timeout_ms) :
               rtpa_motor_move_rel_angle_mdeg(ctx, motor, mdeg, rpm, timeout_ms);
    }
    if (has_um)
    {
        return absolute ?
               rtpa_motor_move_abs_linear_um(ctx, motor, um, rpm, timeout_ms) :
               rtpa_motor_move_rel_linear_um(ctx, motor, um, rpm, timeout_ms);
    }

    return -1;
}

int main(int argc, char **argv)
{
    struct rtpa_motor_context *ctx = NULL;
    struct rtpa_motor_options options = {0};
    char **cmd_argv;
    const char *calibration_json = NULL;
    const char *cmd;
    uint32_t bitrate = 500000U;
    uint32_t motor = 0;
    int cmd_argc;
    int argi = 1;
    int ret = 0;

    if (argc < 2)
    {
        usage(argv[0]);
        return 1;
    }

    while (argi < argc)
    {
        if ((strcmp(argv[argi], "--bitrate") == 0) && ((argi + 1) < argc))
        {
            if (parse_u32(argv[argi + 1], &bitrate) != 0)
            {
                usage(argv[0]);
                return 1;
            }
            argi += 2;
        }
        else if ((strcmp(argv[argi], "--calibration-json") == 0) && ((argi + 1) < argc))
        {
            calibration_json = argv[argi + 1];
            argi += 2;
        }
        else
        {
            break;
        }
    }

    if (argi >= argc)
    {
        usage(argv[0]);
        return 1;
    }

    ret = rtpa_motor_open(&ctx, &options);
    if (ret != 0)
    {
        fprintf(stderr, "rtpa_motor_open failed: %d\n", ret);
        return 1;
    }

    ret = rtpa_motor_set_can_bitrate(ctx, bitrate);
    if (ret != 0)
    {
        usage(argv[0]);
        fprintf(stderr, "invalid CAN bitrate: %" PRIu32 "\n", bitrate);
        rtpa_motor_close(ctx);
        return 1;
    }

    if (calibration_json != NULL)
    {
        ret = rtpa_motor_load_calibration_json(ctx, calibration_json);
        if (ret != 0)
        {
            fprintf(stderr, "load calibration JSON failed: %s ret=%d\n", calibration_json, ret);
            rtpa_motor_close(ctx);
            return 1;
        }
    }

    cmd_argc = argc - argi + 1;
    cmd_argv = argv + argi - 1;
    cmd = cmd_argv[1];
    if (strcmp(cmd, "status") == 0)
    {
        struct rtpa_motor_status_snapshot status;
        bool json = (cmd_argc >= 3) && (strcmp(cmd_argv[2], "--json") == 0);

        ret = rtpa_motor_get_status(ctx, &status);
        if (ret == 0)
        {
            if (json)
            {
                print_status_json(&status);
            }
            else
            {
                print_status_text(&status);
            }
        }
    }
    else if (strcmp(cmd, "move-rel") == 0)
    {
        ret = run_move(ctx, false, cmd_argc, cmd_argv);
    }
    else if (strcmp(cmd, "move-abs") == 0)
    {
        ret = run_move(ctx, true, cmd_argc, cmd_argv);
    }
    else if ((strcmp(cmd, "enable") == 0) || (strcmp(cmd, "disable") == 0) ||
             (strcmp(cmd, "set-zero") == 0) || (strcmp(cmd, "read-pos") == 0))
    {
        if ((cmd_argc < 3) || (motor_from_text(cmd_argv[2], &motor) != 0))
        {
            ret = -1;
        }
        else if (strcmp(cmd, "enable") == 0)
        {
            ret = rtpa_motor_enable(ctx, motor);
        }
        else if (strcmp(cmd, "disable") == 0)
        {
            ret = rtpa_motor_disable(ctx, motor);
        }
        else if (strcmp(cmd, "set-zero") == 0)
        {
            ret = rtpa_motor_set_zero(ctx, motor);
        }
        else
        {
            ret = rtpa_motor_read_pos(ctx, motor);
        }
    }
    else if (strcmp(cmd, "home") == 0)
    {
        uint32_t current_ma = 0;
        uint32_t timeout_ms = 0;
        int64_t offset_counts = 0;
        int i;

        if ((cmd_argc < 3) || (motor_from_text(cmd_argv[2], &motor) != 0))
        {
            ret = -1;
        }
        for (i = 3; (ret == 0) && (i < cmd_argc); i++)
        {
            if ((strcmp(cmd_argv[i], "--current-ma") == 0) && ((i + 1) < cmd_argc))
            {
                ret = parse_u32(cmd_argv[++i], &current_ma);
            }
            else if ((strcmp(cmd_argv[i], "--offset-counts") == 0) && ((i + 1) < cmd_argc))
            {
                ret = parse_i64(cmd_argv[++i], &offset_counts);
            }
            else if ((strcmp(cmd_argv[i], "--timeout-ms") == 0) && ((i + 1) < cmd_argc))
            {
                ret = parse_u32(cmd_argv[++i], &timeout_ms);
            }
            else
            {
                ret = -1;
            }
        }
        if (ret == 0)
        {
            ret = rtpa_motor_home(ctx, motor, current_ma, offset_counts, timeout_ms);
        }
    }
    else if (strcmp(cmd, "stop") == 0)
    {
        motor = MOTOR_ALL;
        if ((cmd_argc >= 3) && (motor_from_text(cmd_argv[2], &motor) != 0))
        {
            ret = -1;
        }
        else
        {
            ret = rtpa_motor_stop(ctx, motor);
        }
    }
    else if (strcmp(cmd, "clear-error") == 0)
    {
        ret = rtpa_motor_clear_error(ctx);
    }
    else
    {
        ret = -1;
    }

    if (ret != 0)
    {
        usage(argv[0]);
        fprintf(stderr, "command failed: %d\n", ret);
    }

    rtpa_motor_close(ctx);
    return (ret == 0) ? 0 : 1;
}
