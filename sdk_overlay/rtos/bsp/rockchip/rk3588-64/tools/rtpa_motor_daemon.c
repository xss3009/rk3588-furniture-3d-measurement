/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Local Unix socket daemon for the RK3588 AMP RT-Thread MKS CAN motor RTPA ABI.
 */

#define _GNU_SOURCE
#include <errno.h>
#include <inttypes.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <unistd.h>

#include "rtpa_motor.h"

#define RTPA_MOTOR_DAEMON_DEFAULT_SOCKET "/run/rtpa-motor.sock"
#define RTPA_MOTOR_DAEMON_DEFAULT_BITRATE 500000U
#define RTPA_MOTOR_DAEMON_DEFAULT_TIMEOUT_MS 30000U
#define RTPA_MOTOR_DAEMON_LINE_MAX 512U
#define RTPA_MOTOR_DAEMON_RESP_MAX 4096U
#define MAX_ABS_TURNTABLE_MDEG 3600000
#define MAX_ABS_LINEAR_UM 10000000
#define MAX_RPM 3000U
#define MIN_TIMEOUT_MS 100U
#define MAX_TIMEOUT_MS 120000U
#define MOTOR_ALL UINT32_MAX

struct daemon_config
{
    const char *socket_path;
    const char *calibration_json_path;
    uint32_t bitrate;
    uint32_t timeout_ms;
    bool once;
};

static volatile sig_atomic_t g_stop_requested;

static void on_signal(int signum)
{
    (void)signum;
    g_stop_requested = 1;
}

static void usage(const char *prog)
{
    fprintf(stderr,
            "usage: %s [--socket <path>] [--bitrate <500000|1000000>] "
            "[--timeout-ms <ms>] [--calibration-json <path>] [--once]\n",
            prog);
}

static int parse_u32_range(const char *text, uint32_t min_value, uint32_t max_value, uint32_t *out)
{
    char *end = NULL;
    unsigned long value;

    if ((text == NULL) || (out == NULL))
    {
        return -EINVAL;
    }

    errno = 0;
    value = strtoul(text, &end, 0);
    if ((errno != 0) || (end == text) || (*end != '\0') ||
        (value < min_value) || (value > max_value))
    {
        return -EINVAL;
    }

    *out = (uint32_t)value;
    return 0;
}

static int parse_int32_range(const char *text, int32_t min_value, int32_t max_value, int32_t *out)
{
    char *end = NULL;
    long value;

    if ((text == NULL) || (out == NULL))
    {
        return -EINVAL;
    }

    errno = 0;
    value = strtol(text, &end, 0);
    if ((errno != 0) || (end == text) || (*end != '\0') ||
        (value < min_value) || (value > max_value))
    {
        return -EINVAL;
    }

    *out = (int32_t)value;
    return 0;
}

static const char *motor_name(uint32_t motor)
{
    switch (motor)
    {
    case RTPA_STEPPER_MOTOR_TURNTABLE:
        return "turntable";
    case RTPA_STEPPER_MOTOR_LINEAR:
        return "linear";
    default:
        return "unknown";
    }
}

static int motor_from_text(const char *text, uint32_t *motor)
{
    uint32_t raw = 0;

    if ((text == NULL) || (motor == NULL))
    {
        return -EINVAL;
    }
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
    if (parse_u32_range(text, 0U, RTPA_STEPPER_MOTOR_COUNT - 1U, &raw) == 0)
    {
        *motor = raw;
        return 0;
    }

    return -EINVAL;
}

static void trim_line(char *line)
{
    size_t len;

    if (line == NULL)
    {
        return;
    }

    len = strlen(line);
    while ((len > 0U) && ((line[len - 1U] == '\n') || (line[len - 1U] == '\r') ||
                          (line[len - 1U] == ' ') || (line[len - 1U] == '\t')))
    {
        line[--len] = '\0';
    }
}

static size_t json_escape_string(char *dst, size_t dst_size, const char *src)
{
    size_t used = 0U;

    if ((dst == NULL) || (dst_size == 0U))
    {
        return 0U;
    }

    if (src == NULL)
    {
        src = "";
    }

    while ((*src != '\0') && ((used + 1U) < dst_size))
    {
        unsigned char ch = (unsigned char)*src++;

        if ((ch == '\\') || (ch == '"'))
        {
            if ((used + 2U) >= dst_size)
            {
                break;
            }
            dst[used++] = '\\';
            dst[used++] = (char)ch;
        }
        else if (ch == '\n')
        {
            if ((used + 2U) >= dst_size)
            {
                break;
            }
            dst[used++] = '\\';
            dst[used++] = 'n';
        }
        else if (ch == '\r')
        {
            if ((used + 2U) >= dst_size)
            {
                break;
            }
            dst[used++] = '\\';
            dst[used++] = 'r';
        }
        else if (ch == '\t')
        {
            if ((used + 2U) >= dst_size)
            {
                break;
            }
            dst[used++] = '\\';
            dst[used++] = 't';
        }
        else if (ch < 0x20U)
        {
            if ((used + 6U) >= dst_size)
            {
                break;
            }
            used += (size_t)snprintf(&dst[used], dst_size - used, "\\u%04x", ch);
        }
        else
        {
            dst[used++] = (char)ch;
        }
    }

    dst[used] = '\0';
    return used;
}

static int json_ok(char *resp, size_t resp_size, const char *command)
{
    char escaped[128];

    json_escape_string(escaped, sizeof(escaped), command);
    return snprintf(resp, resp_size, "{\"ok\":true,\"command\":\"%s\"}\n", escaped);
}

static int json_error(char *resp, size_t resp_size, const char *message, int code)
{
    char escaped[256];

    json_escape_string(escaped, sizeof(escaped), message);
    return snprintf(resp, resp_size, "{\"ok\":false,\"error\":\"%s\",\"code\":%d}\n", escaped, code);
}

static int json_status(char *resp, size_t resp_size, const struct rtpa_motor_status_snapshot *status)
{
    size_t used = 0U;
    uint32_t i;

    if (status == NULL)
    {
        return json_error(resp, resp_size, "missing status", -EINVAL);
    }

    used += (size_t)snprintf(resp + used, resp_size - used,
                             "{\"ok\":true,\"heartbeat\":%" PRIu32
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

    for (i = 0U; (i < RTPA_STEPPER_MOTOR_COUNT) && (used < resp_size); i++)
    {
        const struct rtpa_stepper_motor_status *m = &status->motors[i];

        used += (size_t)snprintf(resp + used, resp_size - used,
                                 "%s{\"motor\":%" PRIu32
                                 ",\"axis\":\"%s\""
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
                                 motor_name(m->motor),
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

    if (used < resp_size)
    {
        used += (size_t)snprintf(resp + used, resp_size - used, "]}\n");
    }

    if (used >= resp_size)
    {
        resp[resp_size - 1U] = '\0';
        return (int)(resp_size - 1U);
    }

    return (int)used;
}

static int split_args(char *line, char **argv, int max_argc)
{
    int argc = 0;
    char *save = NULL;
    char *token;

    token = strtok_r(line, " \t", &save);
    while ((token != NULL) && (argc < max_argc))
    {
        argv[argc++] = token;
        token = strtok_r(NULL, " \t", &save);
    }

    if (token != NULL)
    {
        return -E2BIG;
    }

    return argc;
}

static int parse_common_motion_args(int argc, char **argv, int first,
                                    uint32_t *rpm, uint32_t *timeout_ms)
{
    if (rpm == NULL || timeout_ms == NULL)
    {
        return -EINVAL;
    }

    *rpm = 60U;
    *timeout_ms = RTPA_MOTOR_DAEMON_DEFAULT_TIMEOUT_MS;

    if (first < argc)
    {
        if (parse_u32_range(argv[first], 1U, MAX_RPM, rpm) != 0)
        {
            return -EINVAL;
        }
    }
    if ((first + 1) < argc)
    {
        if (parse_u32_range(argv[first + 1], MIN_TIMEOUT_MS, MAX_TIMEOUT_MS, timeout_ms) != 0)
        {
            return -EINVAL;
        }
    }
    if ((first + 2) < argc)
    {
        return -EINVAL;
    }

    return 0;
}

static int handle_command(struct rtpa_motor_context *ctx, char *line, char *resp, size_t resp_size)
{
    char *argv[8];
    int argc;
    int ret = 0;
    uint32_t motor = 0U;
    uint32_t rpm = 0U;
    uint32_t timeout_ms = 0U;
    int32_t value = 0;

    trim_line(line);
    if (line[0] == '\0')
    {
        return json_error(resp, resp_size, "empty command", -EINVAL);
    }

    argc = split_args(line, argv, (int)(sizeof(argv) / sizeof(argv[0])));
    if (argc < 0)
    {
        return json_error(resp, resp_size, "too many command arguments", argc);
    }
    if (argc < 1)
    {
        return json_error(resp, resp_size, "empty command", -EINVAL);
    }

    if (strcmp(argv[0], "status") == 0)
    {
        struct rtpa_motor_status_snapshot status;

        if (argc != 1)
        {
            return json_error(resp, resp_size, "usage: status", -EINVAL);
        }
        ret = rtpa_motor_get_status(ctx, &status);
        if (ret != 0)
        {
            return json_error(resp, resp_size, "status failed", ret);
        }
        return json_status(resp, resp_size, &status);
    }
    if (strcmp(argv[0], "clear-error") == 0)
    {
        if (argc != 1)
        {
            return json_error(resp, resp_size, "usage: clear-error", -EINVAL);
        }
        ret = rtpa_motor_clear_error(ctx);
        return (ret == 0) ? json_ok(resp, resp_size, argv[0]) : json_error(resp, resp_size, "clear-error failed", ret);
    }
    if (strcmp(argv[0], "stop-all") == 0)
    {
        if (argc != 1)
        {
            return json_error(resp, resp_size, "usage: stop-all", -EINVAL);
        }
        ret = rtpa_motor_stop(ctx, MOTOR_ALL);
        return (ret == 0) ? json_ok(resp, resp_size, argv[0]) : json_error(resp, resp_size, "stop-all failed", ret);
    }
    if ((strcmp(argv[0], "stop") == 0) || (strcmp(argv[0], "enable") == 0) ||
        (strcmp(argv[0], "disable") == 0) || (strcmp(argv[0], "set-zero") == 0) ||
        (strcmp(argv[0], "read-pos") == 0))
    {
        if ((argc != 2) || (motor_from_text(argv[1], &motor) != 0))
        {
            return json_error(resp, resp_size, "usage: command <turntable|linear|all>", -EINVAL);
        }
        if ((motor == MOTOR_ALL) && (strcmp(argv[0], "stop") != 0))
        {
            return json_error(resp, resp_size, "all is only valid for stop", -EINVAL);
        }

        if (strcmp(argv[0], "stop") == 0)
        {
            ret = rtpa_motor_stop(ctx, motor);
        }
        else if (strcmp(argv[0], "enable") == 0)
        {
            ret = rtpa_motor_enable(ctx, motor);
        }
        else if (strcmp(argv[0], "disable") == 0)
        {
            ret = rtpa_motor_disable(ctx, motor);
        }
        else if (strcmp(argv[0], "set-zero") == 0)
        {
            ret = rtpa_motor_set_zero(ctx, motor);
        }
        else
        {
            ret = rtpa_motor_read_pos(ctx, motor);
        }

        return (ret == 0) ? json_ok(resp, resp_size, argv[0]) : json_error(resp, resp_size, "motor command failed", ret);
    }
    if ((strcmp(argv[0], "move-rel-turntable") == 0) || (strcmp(argv[0], "move-abs-turntable") == 0))
    {
        if ((argc < 2) || (parse_int32_range(argv[1], -MAX_ABS_TURNTABLE_MDEG, MAX_ABS_TURNTABLE_MDEG, &value) != 0) ||
            (parse_common_motion_args(argc, argv, 2, &rpm, &timeout_ms) != 0))
        {
            return json_error(resp, resp_size, "usage: move-rel-turntable <mdeg> [rpm] [timeout_ms]", -EINVAL);
        }
        ret = (strcmp(argv[0], "move-rel-turntable") == 0) ?
              rtpa_motor_move_rel_angle_mdeg(ctx, RTPA_STEPPER_MOTOR_TURNTABLE, value, rpm, timeout_ms) :
              rtpa_motor_move_abs_angle_mdeg(ctx, RTPA_STEPPER_MOTOR_TURNTABLE, value, rpm, timeout_ms);
        return (ret == 0) ? json_ok(resp, resp_size, argv[0]) : json_error(resp, resp_size, "turntable move failed", ret);
    }
    if ((strcmp(argv[0], "move-rel-linear") == 0) || (strcmp(argv[0], "move-abs-linear") == 0))
    {
        if ((argc < 2) || (parse_int32_range(argv[1], -MAX_ABS_LINEAR_UM, MAX_ABS_LINEAR_UM, &value) != 0) ||
            (parse_common_motion_args(argc, argv, 2, &rpm, &timeout_ms) != 0))
        {
            return json_error(resp, resp_size, "usage: move-rel-linear <um> [rpm] [timeout_ms]", -EINVAL);
        }
        ret = (strcmp(argv[0], "move-rel-linear") == 0) ?
              rtpa_motor_move_rel_linear_um(ctx, RTPA_STEPPER_MOTOR_LINEAR, value, rpm, timeout_ms) :
              rtpa_motor_move_abs_linear_um(ctx, RTPA_STEPPER_MOTOR_LINEAR, value, rpm, timeout_ms);
        return (ret == 0) ? json_ok(resp, resp_size, argv[0]) : json_error(resp, resp_size, "linear move failed", ret);
    }

    return json_error(resp, resp_size, "unknown command", -EINVAL);
}

static int write_all(int fd, const char *buf, size_t len)
{
    size_t sent = 0U;

    while (sent < len)
    {
        ssize_t ret = write(fd, buf + sent, len - sent);

        if (ret < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            return -errno;
        }
        if (ret == 0)
        {
            return -EIO;
        }
        sent += (size_t)ret;
    }

    return 0;
}

static void serve_client(int client_fd, struct rtpa_motor_context *ctx)
{
    char line[RTPA_MOTOR_DAEMON_LINE_MAX];
    char resp[RTPA_MOTOR_DAEMON_RESP_MAX];
    size_t used = 0U;

    for (;;)
    {
        char ch;
        ssize_t ret = read(client_fd, &ch, 1U);

        if (ret < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            break;
        }
        if (ret == 0)
        {
            break;
        }
        if (used >= (sizeof(line) - 1U))
        {
            (void)json_error(resp, sizeof(resp), "command line too long", -E2BIG);
            (void)write_all(client_fd, resp, strlen(resp));
            break;
        }

        line[used++] = ch;
        if (ch == '\n')
        {
            line[used] = '\0';
            (void)handle_command(ctx, line, resp, sizeof(resp));
            (void)write_all(client_fd, resp, strlen(resp));
            used = 0U;
        }
    }

    if (used > 0U)
    {
        line[used] = '\0';
        (void)handle_command(ctx, line, resp, sizeof(resp));
        (void)write_all(client_fd, resp, strlen(resp));
    }
}

static int create_server_socket(const struct daemon_config *cfg)
{
    struct sockaddr_un addr;
    mode_t old_umask;
    int fd;
    size_t path_len;

    if ((cfg == NULL) || (cfg->socket_path == NULL))
    {
        return -EINVAL;
    }

    path_len = strlen(cfg->socket_path);
    if ((path_len == 0U) || (path_len >= sizeof(addr.sun_path)))
    {
        return -ENAMETOOLONG;
    }

    fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0)
    {
        return -errno;
    }

    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    memcpy(addr.sun_path, cfg->socket_path, path_len + 1U);

    (void)unlink(cfg->socket_path);
    old_umask = umask(0007);
    if (bind(fd, (const struct sockaddr *)&addr, sizeof(addr)) != 0)
    {
        int ret = -errno;
        (void)umask(old_umask);
        close(fd);
        return ret;
    }
    (void)umask(old_umask);

    if (chmod(cfg->socket_path, 0660) != 0)
    {
        int ret = -errno;
        close(fd);
        (void)unlink(cfg->socket_path);
        return ret;
    }

    if (listen(fd, 4) != 0)
    {
        int ret = -errno;
        close(fd);
        (void)unlink(cfg->socket_path);
        return ret;
    }

    return fd;
}

static int parse_args(int argc, char **argv, struct daemon_config *cfg)
{
    int i;

    if ((cfg == NULL) || (argv == NULL))
    {
        return -EINVAL;
    }

    cfg->socket_path = RTPA_MOTOR_DAEMON_DEFAULT_SOCKET;
    cfg->calibration_json_path = getenv("RTPA_MOTOR_DAEMON_CALIBRATION_JSON");
    if ((cfg->calibration_json_path != NULL) && (cfg->calibration_json_path[0] == '\0'))
    {
        cfg->calibration_json_path = NULL;
    }
    cfg->bitrate = RTPA_MOTOR_DAEMON_DEFAULT_BITRATE;
    cfg->timeout_ms = RTPA_MOTOR_DAEMON_DEFAULT_TIMEOUT_MS;
    cfg->once = false;

    for (i = 1; i < argc; i++)
    {
        if ((strcmp(argv[i], "--socket") == 0) && ((i + 1) < argc))
        {
            cfg->socket_path = argv[++i];
        }
        else if ((strcmp(argv[i], "--bitrate") == 0) && ((i + 1) < argc))
        {
            if (parse_u32_range(argv[++i], 500000U, 1000000U, &cfg->bitrate) != 0)
            {
                return -EINVAL;
            }
            if ((cfg->bitrate != 500000U) && (cfg->bitrate != 1000000U))
            {
                return -EINVAL;
            }
        }
        else if ((strcmp(argv[i], "--timeout-ms") == 0) && ((i + 1) < argc))
        {
            if (parse_u32_range(argv[++i], MIN_TIMEOUT_MS, MAX_TIMEOUT_MS, &cfg->timeout_ms) != 0)
            {
                return -EINVAL;
            }
        }
        else if ((strcmp(argv[i], "--calibration-json") == 0) && ((i + 1) < argc))
        {
            cfg->calibration_json_path = argv[++i];
        }
        else if (strcmp(argv[i], "--once") == 0)
        {
            cfg->once = true;
        }
        else if ((strcmp(argv[i], "-h") == 0) || (strcmp(argv[i], "--help") == 0))
        {
            return 1;
        }
        else
        {
            return -EINVAL;
        }
    }

    return 0;
}

int main(int argc, char **argv)
{
    struct daemon_config cfg;
    struct rtpa_motor_context *ctx = NULL;
    struct rtpa_motor_options options;
    int server_fd;
    int ret;

    ret = parse_args(argc, argv, &cfg);
    if (ret != 0)
    {
        usage(argv[0]);
        return (ret > 0) ? 0 : 1;
    }

    memset(&options, 0, sizeof(options));
    options.timeout_ms = cfg.timeout_ms;

    ret = rtpa_motor_open(&ctx, &options);
    if (ret != 0)
    {
        fprintf(stderr, "rtpa_motor_open failed: %d\n", ret);
        return 1;
    }

    ret = rtpa_motor_set_can_bitrate(ctx, cfg.bitrate);
    if (ret != 0)
    {
        fprintf(stderr, "invalid CAN bitrate: %" PRIu32 "\n", cfg.bitrate);
        rtpa_motor_close(ctx);
        return 1;
    }

    if (cfg.calibration_json_path != NULL)
    {
        ret = rtpa_motor_load_calibration_json(ctx, cfg.calibration_json_path);
        if (ret != 0)
        {
            fprintf(stderr, "load calibration JSON failed: %s ret=%d\n",
                    cfg.calibration_json_path, ret);
            rtpa_motor_close(ctx);
            return 1;
        }
    }

    signal(SIGTERM, on_signal);
    signal(SIGINT, on_signal);
    signal(SIGPIPE, SIG_IGN);

    server_fd = create_server_socket(&cfg);
    if (server_fd < 0)
    {
        fprintf(stderr, "create server socket failed: %d\n", server_fd);
        rtpa_motor_close(ctx);
        return 1;
    }

    fprintf(stderr, "rtpa_motor_daemon listening on %s bitrate=%" PRIu32 " calibration=%s\n",
            cfg.socket_path,
            cfg.bitrate,
            (cfg.calibration_json_path != NULL) ? cfg.calibration_json_path : "none");

    while (!g_stop_requested)
    {
        int client_fd = accept4(server_fd, NULL, NULL, SOCK_CLOEXEC);

        if (client_fd < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            fprintf(stderr, "accept failed: %d\n", errno);
            break;
        }

        serve_client(client_fd, ctx);
        close(client_fd);

        if (cfg.once)
        {
            break;
        }
    }

    close(server_fd);
    (void)unlink(cfg.socket_path);
    rtpa_motor_close(ctx);
    return 0;
}
