#define _GNU_SOURCE

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#define RTPA_STEPPER_LOCK_PATH "/tmp/rtpa_motor_owner_protocol_test.stepper.lock"
#define RTPA_GIMBAL_LOCK_PATH  "/tmp/rtpa_motor_owner_protocol_test.gimbal.lock"
#define RTPA_LINKAGE_LOCK_PATH "/tmp/rtpa_motor_owner_protocol_test.linkage.lock"

static int g_fail_pwrite_call;
static int g_pwrite_calls;
static int g_fail_proc_identity;
static int g_fail_lock_open_call;
static int g_lock_open_calls;

static ssize_t test_pwrite(int fd, const void *buf, size_t count, off_t offset);
static int test_open(const char *path, int flags, ...);

#define pwrite test_pwrite
#define open test_open
#include "../tools/rtpa_motor.c"
#undef open
#undef pwrite

struct test_shared
{
    struct rtpa_stepper_block stepper;
    struct rtpa_gimbal_block gimbal;
    struct rtpa_linkage_block linkage;
};

enum test_slot
{
    TEST_SLOT_STEPPER = 0,
    TEST_SLOT_GIMBAL,
    TEST_SLOT_LINKAGE,
    TEST_SLOT_COUNT,
};

static ssize_t test_pwrite(int fd, const void *buf, size_t count, off_t offset)
{
    ++g_pwrite_calls;
    if ((g_fail_pwrite_call > 0) && (g_pwrite_calls == g_fail_pwrite_call))
    {
        errno = EIO;
        return -1;
    }
    return pwrite(fd, buf, count, offset);
}

static int test_open(const char *path, int flags, ...)
{
    va_list ap;
    mode_t mode = 0;
    int fd;

    if (g_fail_proc_identity && (strncmp(path, "/proc/", 6U) == 0))
    {
        errno = EIO;
        return -1;
    }
    if (strncmp(path, "/tmp/rtpa_motor_owner_protocol_test.", 36U) == 0)
    {
        ++g_lock_open_calls;
        if ((g_fail_lock_open_call > 0) &&
            (g_lock_open_calls == g_fail_lock_open_call))
        {
            errno = EIO;
            return -1;
        }
    }

    va_start(ap, flags);
    if ((flags & O_CREAT) != 0)
    {
        mode = (mode_t)va_arg(ap, int);
    }
    va_end(ap);

    fd = ((flags & O_CREAT) != 0) ? open(path, flags, mode) : open(path, flags);
    return fd;
}

static void remove_lock_files(void)
{
    (void)unlink(RTPA_STEPPER_LOCK_PATH);
    (void)unlink(RTPA_GIMBAL_LOCK_PATH);
    (void)unlink(RTPA_LINKAGE_LOCK_PATH);
}

static void init_shared(struct test_shared *shared)
{
    memset(shared, 0, sizeof(*shared));
    shared->stepper.magic = RTPA_STEPPER_MAGIC;
    shared->stepper.version = RTPA_STEPPER_VERSION;
    shared->stepper.size = RTPA_STEPPER_SIZE;
    shared->gimbal.magic = RTPA_GIMBAL_MAGIC;
    shared->gimbal.version = RTPA_GIMBAL_VERSION;
    shared->gimbal.size = RTPA_GIMBAL_SIZE;
    shared->linkage.magic = RTPA_LINKAGE_MAGIC;
    shared->linkage.version = RTPA_LINKAGE_VERSION;
    shared->linkage.size = RTPA_LINKAGE_SIZE;
}

static void init_context(struct rtpa_motor_context *ctx, struct test_shared *shared)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->fd = -1;
    ctx->timeout_ms = 1000U;
    ctx->can_bitrate = 500000U;
    ctx->stepper = &shared->stepper;
    ctx->gimbal = &shared->gimbal;
    ctx->linkage = &shared->linkage;
}

static volatile uint32_t *slot_seq(struct test_shared *shared, enum test_slot slot)
{
    switch (slot)
    {
        case TEST_SLOT_STEPPER:
            return &shared->stepper.cmd.seq;
        case TEST_SLOT_GIMBAL:
            return &shared->gimbal.cmd.seq;
        case TEST_SLOT_LINKAGE:
            return &shared->linkage.cmd.seq;
        case TEST_SLOT_COUNT:
            break;
    }
    abort();
}

static volatile uint32_t *slot_ack(struct test_shared *shared, enum test_slot slot)
{
    switch (slot)
    {
        case TEST_SLOT_STEPPER:
            return &shared->stepper.cmd.ack;
        case TEST_SLOT_GIMBAL:
            return &shared->gimbal.cmd.ack;
        case TEST_SLOT_LINKAGE:
            return &shared->linkage.cmd.ack;
        case TEST_SLOT_COUNT:
            break;
    }
    abort();
}

static void acknowledge(struct test_shared *shared, enum test_slot slot, uint32_t seq)
{
    switch (slot)
    {
        case TEST_SLOT_STEPPER:
            shared->stepper.cmd.result = RTPA_STEPPER_RESULT_OK;
            break;
        case TEST_SLOT_GIMBAL:
            shared->gimbal.cmd.result = RTPA_GIMBAL_RESULT_OK;
            break;
        case TEST_SLOT_LINKAGE:
            shared->linkage.cmd.result = RTPA_LINKAGE_RESULT_OK;
            break;
        case TEST_SLOT_COUNT:
            break;
    }
    __sync_synchronize();
    *slot_ack(shared, slot) = seq;
    __sync_synchronize();
}

static int issue(struct rtpa_motor_context *ctx, enum test_slot slot, uint32_t marker)
{
    if (slot == TEST_SLOT_STEPPER)
    {
        struct rtpa_stepper_cmd req;

        memset(&req, 0, sizeof(req));
        req.cmd = RTPA_STEPPER_CMD_ENABLE;
        req.motor = RTPA_STEPPER_MOTOR_TURNTABLE;
        req.can_bitrate = marker;
        req.timeout_ms = 1000U;
        return send_cmd(ctx, &req);
    }
    if (slot == TEST_SLOT_GIMBAL)
    {
        struct rtpa_gimbal_cmd req;

        memset(&req, 0, sizeof(req));
        req.cmd = RTPA_GIMBAL_CMD_SET_BAUD;
        req.axis = RTPA_GIMBAL_AXIS_PAN;
        req.baudrate = marker;
        req.timeout_ms = 1000U;
        return send_gimbal_cmd(ctx, &req);
    }
    else
    {
        struct rtpa_linkage_cmd req;

        memset(&req, 0, sizeof(req));
        req.cmd = RTPA_LINKAGE_CMD_CAPTURE_DONE;
        req.capture_done_seq = marker;
        req.timeout_ms = 1000U;
        return send_linkage_cmd(ctx, &req);
    }
}

static const char *slot_lock_path(enum test_slot slot)
{
    switch (slot)
    {
        case TEST_SLOT_STEPPER:
            return RTPA_STEPPER_LOCK_PATH;
        case TEST_SLOT_GIMBAL:
            return RTPA_GIMBAL_LOCK_PATH;
        case TEST_SLOT_LINKAGE:
            return RTPA_LINKAGE_LOCK_PATH;
        case TEST_SLOT_COUNT:
            break;
    }
    abort();
}

static int read_owner(enum test_slot slot, struct rtpa_cmd_owner *owner)
{
    struct rtpa_cmd_lock_state state;
    const char *path = slot_lock_path(slot);
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    ssize_t got;

    if (fd < 0)
    {
        return -errno;
    }
    got = pread(fd, &state, sizeof(state), 0);
    close(fd);
    if (got != (ssize_t)sizeof(state))
    {
        return -EIO;
    }
    if ((state.magic != RTPA_CMD_LOCK_MAGIC) ||
        (state.version != RTPA_CMD_LOCK_VERSION) ||
        (state.size != sizeof(state)))
    {
        return -EPROTO;
    }
    *owner = state.owners[slot];
    return 0;
}

static int wait_pending(struct test_shared *shared, enum test_slot slot,
                        uint32_t timeout_ms, uint32_t *seq)
{
    uint64_t deadline = monotonic_ms() + timeout_ms;

    while (monotonic_ms() < deadline)
    {
        uint32_t current = *slot_seq(shared, slot);

        if ((current != 0U) && (current != *slot_ack(shared, slot)))
        {
            *seq = current;
            return 0;
        }
        usleep(1000U);
    }
    return -ETIMEDOUT;
}

static int run_owner_write_failure(enum test_slot slot)
{
    struct test_shared shared;
    struct rtpa_motor_context ctx;
    int ret;

    remove_lock_files();
    init_shared(&shared);
    init_context(&ctx, &shared);
    g_pwrite_calls = 0;
    g_fail_pwrite_call = 1;
    g_fail_proc_identity = 0;
    ret = issue(&ctx, slot, 0x1100U + (uint32_t)slot);
    g_fail_pwrite_call = 0;
    remove_lock_files();
    if ((ret != -EIO) || (*slot_seq(&shared, slot) != 0U) ||
        (*slot_ack(&shared, slot) != 0U))
    {
        fprintf(stderr, "slot %d published seq after owner pwrite failure: ret=%d seq=%u\n",
                slot, ret, *slot_seq(&shared, slot));
        return -1;
    }
    return 0;
}

static int run_identity_failure(enum test_slot slot)
{
    struct test_shared shared;
    struct rtpa_motor_context ctx;
    int ret;

    remove_lock_files();
    init_shared(&shared);
    init_context(&ctx, &shared);
    g_pwrite_calls = 0;
    g_fail_pwrite_call = 0;
    g_fail_proc_identity = 1;
    ret = issue(&ctx, slot, 0x2200U + (uint32_t)slot);
    g_fail_proc_identity = 0;
    remove_lock_files();
    if ((ret >= 0) || (*slot_seq(&shared, slot) != 0U))
    {
        fprintf(stderr, "slot %d ignored process identity failure: ret=%d seq=%u\n",
                slot, ret, *slot_seq(&shared, slot));
        return -1;
    }
    return 0;
}

static int run_clear_failure_recovery(enum test_slot slot)
{
    struct test_shared *shared;
    struct rtpa_motor_context ctx;
    struct rtpa_cmd_owner owner;
    uint32_t first_seq;
    uint32_t second_seq;
    pid_t first;
    pid_t second;
    int status;
    int ret;

    remove_lock_files();
    shared = mmap(NULL, sizeof(*shared), PROT_READ | PROT_WRITE,
                  MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (shared == MAP_FAILED)
    {
        return -1;
    }
    init_shared(shared);
    init_context(&ctx, shared);

    first = fork();
    if (first == 0)
    {
        g_pwrite_calls = 0;
        g_fail_pwrite_call = 2;
        g_fail_proc_identity = 0;
        _exit(issue(&ctx, slot, 0x3300U + (uint32_t)slot) == 0 ? 0 : 1);
    }
    if ((first < 0) || (wait_pending(shared, slot, 500U, &first_seq) != 0))
    {
        return -1;
    }
    acknowledge(shared, slot, first_seq);
    if ((waitpid(first, &status, 0) != first) || !WIFEXITED(status) ||
        (WEXITSTATUS(status) != 0))
    {
        fprintf(stderr, "slot %d changed remote success into local cleanup failure\n", slot);
        return -1;
    }
    if ((read_owner(slot, &owner) != 0) || (owner.pid != (int32_t)first) ||
        (owner.seq != first_seq) || (owner.start_time == 0U))
    {
        fprintf(stderr, "slot %d did not retain a valid owner after cleanup failure\n", slot);
        return -1;
    }

    second = fork();
    if (second == 0)
    {
        g_pwrite_calls = 0;
        g_fail_pwrite_call = 0;
        g_fail_proc_identity = 0;
        _exit(issue(&ctx, slot, 0x4400U + (uint32_t)slot) == 0 ? 0 : 1);
    }
    if ((second < 0) || (wait_pending(shared, slot, 1000U, &second_seq) != 0) ||
        (second_seq == first_seq))
    {
        return -1;
    }
    acknowledge(shared, slot, second_seq);
    ret = (waitpid(second, &status, 0) == second) && WIFEXITED(status) &&
          (WEXITSTATUS(status) == 0) ? 0 : -1;
    remove_lock_files();
    (void)munmap(shared, sizeof(*shared));
    return ret;
}

static int run_relock_failure_after_ack(enum test_slot slot)
{
    struct test_shared *shared;
    struct rtpa_motor_context ctx;
    uint32_t seq;
    pid_t sender;
    int status;

    remove_lock_files();
    shared = mmap(NULL, sizeof(*shared), PROT_READ | PROT_WRITE,
                  MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (shared == MAP_FAILED)
    {
        return -1;
    }
    init_shared(shared);
    init_context(&ctx, shared);

    sender = fork();
    if (sender == 0)
    {
        g_pwrite_calls = 0;
        g_fail_pwrite_call = 0;
        g_fail_proc_identity = 0;
        g_lock_open_calls = 0;
        g_fail_lock_open_call = 2;
        _exit(issue(&ctx, slot, 0x5500U + (uint32_t)slot) == 0 ? 0 : 1);
    }
    if ((sender < 0) || (wait_pending(shared, slot, 500U, &seq) != 0))
    {
        return -1;
    }
    acknowledge(shared, slot, seq);
    status = ((waitpid(sender, &status, 0) == sender) && WIFEXITED(status) &&
              (WEXITSTATUS(status) == 0)) ? 0 : -1;
    if (status != 0)
    {
        fprintf(stderr,
                "slot %d changed ACK success into relock cleanup failure\n", slot);
    }
    g_fail_lock_open_call = 0;
    remove_lock_files();
    (void)munmap(shared, sizeof(*shared));
    return status;
}

static int run_pid_reuse_checks(void)
{
    struct rtpa_cmd_owner owner;
    uint64_t start_time;

    if (rtpa_proc_identity(getpid(), &start_time, NULL) != 0 || start_time == 0U)
    {
        return -1;
    }
    owner.pid = (int32_t)getpid();
    owner.seq = 1U;
    owner.start_time = start_time + 1U;
    if (rtpa_cmd_owner_alive(&owner))
    {
        fprintf(stderr, "reused PID with a different start_time remained owner\n");
        return -1;
    }

    g_fail_proc_identity = 1;
    owner.start_time = start_time;
    if (!rtpa_cmd_owner_alive(&owner))
    {
        g_fail_proc_identity = 0;
        fprintf(stderr, "unreadable owner identity allowed unsafe takeover\n");
        return -1;
    }
    g_fail_proc_identity = 0;

    owner.start_time = 0U;
    if (!rtpa_cmd_owner_alive(&owner))
    {
        fprintf(stderr, "missing owner start_time acted as a wildcard takeover\n");
        return -1;
    }
    return 0;
}

static int run_owner_match_checks(void)
{
    struct rtpa_cmd_owner owner;
    uint64_t start_time;

    if (rtpa_proc_identity(getpid(), &start_time, NULL) != 0 || start_time == 0U)
    {
        return -1;
    }
    owner.pid = (int32_t)getpid();
    owner.seq = 1U;
    owner.start_time = start_time;
    if (!rtpa_cmd_owner_matches(&owner, start_time))
    {
        return -1;
    }
    owner.start_time = 0U;
    if (rtpa_cmd_owner_matches(&owner, start_time))
    {
        return -1;
    }
    owner.start_time = start_time + 1U;
    return rtpa_cmd_owner_matches(&owner, start_time) ? -1 : 0;
}

int main(void)
{
    enum test_slot slot;

    for (slot = TEST_SLOT_STEPPER; slot < TEST_SLOT_COUNT; ++slot)
    {
        if ((run_owner_write_failure(slot) != 0) ||
            (run_identity_failure(slot) != 0) ||
            (run_clear_failure_recovery(slot) != 0) ||
            (run_relock_failure_after_ack(slot) != 0))
        {
            return EXIT_FAILURE;
        }
    }
    if (run_pid_reuse_checks() != 0)
    {
        return EXIT_FAILURE;
    }
    if (run_owner_match_checks() != 0)
    {
        fprintf(stderr, "owner PID/start-time matching is not exact\n");
        return EXIT_FAILURE;
    }
    puts("RTPA motor owner protocol tests passed.");
    return EXIT_SUCCESS;
}
