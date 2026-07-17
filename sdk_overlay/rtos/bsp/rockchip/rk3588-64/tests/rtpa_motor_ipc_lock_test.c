#define _GNU_SOURCE

#include <errno.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "../tools/rtpa_motor.c"

#define TEST_CHILDREN          16
#define TEST_COMMAND_TIMEOUT_MS 1000U
#define TEST_CASE_TIMEOUT_MS    1800U
#define TEST_ACK_DELAY_US       20000U

enum test_slot
{
    TEST_SLOT_STEPPER = 0,
    TEST_SLOT_GIMBAL,
    TEST_SLOT_LINKAGE,
};

struct test_shared
{
    volatile uint32_t start;
    struct rtpa_stepper_block stepper;
    struct rtpa_gimbal_block gimbal;
    struct rtpa_linkage_block linkage;
};

static uint32_t test_base(unsigned int tag)
{
    return 0x60000000U | (((uint32_t)getpid() & 0xFFFFU) << 8) | (tag & 0xFFU);
}

static void cleanup_lock_file(uint32_t shm_base)
{
    char path[96];

    (void)snprintf(path, sizeof(path), "/tmp/rtpa_motor_cmd_stepper_%08x.lock", shm_base);
    (void)unlink(path);
    (void)snprintf(path, sizeof(path), "/tmp/rtpa_motor_cmd_gimbal_%08x.lock", shm_base);
    (void)unlink(path);
    (void)snprintf(path, sizeof(path), "/tmp/rtpa_motor_cmd_linkage_%08x.lock", shm_base);
    (void)unlink(path);
}

static void slot_lock_path(uint32_t shm_base, enum test_slot slot,
                           char *path, size_t path_size)
{
    const char *format;

    switch (slot)
    {
        case TEST_SLOT_STEPPER:
            format = "/tmp/rtpa_motor_cmd_stepper_%08x.lock";
            break;
        case TEST_SLOT_GIMBAL:
            format = "/tmp/rtpa_motor_cmd_gimbal_%08x.lock";
            break;
        case TEST_SLOT_LINKAGE:
            format = "/tmp/rtpa_motor_cmd_linkage_%08x.lock";
            break;
        default:
            abort();
    }
    (void)snprintf(path, path_size, format, shm_base);
}

static int same_slot_lock_is_available(uint32_t shm_base, enum test_slot slot)
{
    struct flock fl;
    char path[96];
    int fd;
    int available;

    slot_lock_path(shm_base, slot, path, sizeof(path));
    fd = open(path, O_RDWR | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0)
    {
        return 0;
    }
    memset(&fl, 0, sizeof(fl));
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;
    if (fcntl(fd, F_OFD_SETLK, &fl) == 0)
    {
        available = 1;
        fl.l_type = F_UNLCK;
        (void)fcntl(fd, F_OFD_SETLK, &fl);
    }
    else
    {
        available = 0;
    }
    close(fd);
    return available;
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

static void init_context(struct rtpa_motor_context *ctx,
                         struct test_shared *shared,
                         uint32_t shm_base)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->fd = -1;
    ctx->shm_base = shm_base;
    ctx->shm_size = sizeof(*shared);
    ctx->timeout_ms = TEST_COMMAND_TIMEOUT_MS;
    ctx->can_bitrate = 500000U;
    ctx->base = (volatile uint8_t *)shared;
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
    }
    abort();
}

static uint32_t slot_marker(struct test_shared *shared, enum test_slot slot)
{
    switch (slot)
    {
        case TEST_SLOT_STEPPER:
            return shared->stepper.cmd.can_bitrate;
        case TEST_SLOT_GIMBAL:
            return shared->gimbal.cmd.baudrate;
        case TEST_SLOT_LINKAGE:
            return shared->linkage.cmd.capture_done_seq;
    }
    abort();
}

static void acknowledge_slot(struct test_shared *shared, enum test_slot slot, uint32_t seq)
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
    }
    __sync_synchronize();
    *slot_ack(shared, slot) = seq;
    __sync_synchronize();
}

static int issue_command(struct rtpa_motor_context *ctx,
                         enum test_slot slot,
                         uint32_t marker)
{
    if (slot == TEST_SLOT_STEPPER)
    {
        struct rtpa_stepper_cmd req;

        memset(&req, 0, sizeof(req));
        req.cmd = RTPA_STEPPER_CMD_ENABLE;
        req.motor = RTPA_STEPPER_MOTOR_TURNTABLE;
        req.can_bitrate = marker;
        req.timeout_ms = TEST_COMMAND_TIMEOUT_MS;
        return send_cmd(ctx, &req);
    }
    if (slot == TEST_SLOT_GIMBAL)
    {
        struct rtpa_gimbal_cmd req;

        memset(&req, 0, sizeof(req));
        req.cmd = RTPA_GIMBAL_CMD_SET_BAUD;
        req.axis = RTPA_GIMBAL_AXIS_PAN;
        req.baudrate = marker;
        req.timeout_ms = TEST_COMMAND_TIMEOUT_MS;
        return send_gimbal_cmd(ctx, &req);
    }
    else
    {
        struct rtpa_linkage_cmd req;

        memset(&req, 0, sizeof(req));
        req.cmd = RTPA_LINKAGE_CMD_CAPTURE_DONE;
        req.capture_done_seq = marker;
        req.timeout_ms = TEST_COMMAND_TIMEOUT_MS;
        return send_linkage_cmd(ctx, &req);
    }
}

static pid_t start_sender(struct rtpa_motor_context *ctx,
                          struct test_shared *shared,
                          enum test_slot slot,
                          uint32_t marker,
                          int use_gate)
{
    pid_t pid = fork();

    if (pid != 0)
    {
        return pid;
    }

    if (use_gate != 0)
    {
        while (shared->start == 0U)
        {
            usleep(100U);
        }
        __sync_synchronize();
    }
    _exit(issue_command(ctx, slot, marker) == 0 ? 0 : 1);
}

static int wait_sender(pid_t pid, uint32_t timeout_ms)
{
    uint64_t deadline = monotonic_ms() + timeout_ms;
    int status;

    while (monotonic_ms() < deadline)
    {
        pid_t ret = waitpid(pid, &status, WNOHANG);

        if (ret == pid)
        {
            return WIFEXITED(status) && (WEXITSTATUS(status) == 0) ? 0 : -1;
        }
        if (ret < 0)
        {
            return -1;
        }
        usleep(1000U);
    }

    (void)kill(pid, SIGKILL);
    (void)waitpid(pid, &status, 0);
    return -1;
}

static int wait_slot_pending(struct test_shared *shared,
                             enum test_slot slot,
                             uint32_t timeout_ms,
                             uint32_t *seq)
{
    uint64_t deadline = monotonic_ms() + timeout_ms;

    while (monotonic_ms() < deadline)
    {
        uint32_t current_seq = *slot_seq(shared, slot);

        __sync_synchronize();
        if ((current_seq != 0U) && (current_seq != *slot_ack(shared, slot)))
        {
            if (seq != NULL)
            {
                *seq = current_seq;
            }
            return 0;
        }
        usleep(500U);
    }
    return -1;
}

static int run_concurrent_case(struct test_shared *shared,
                               enum test_slot slot,
                               unsigned int tag)
{
    struct rtpa_motor_context ctx;
    pid_t children[TEST_CHILDREN];
    uint32_t markers[TEST_CHILDREN];
    uint32_t seqs[TEST_CHILDREN];
    uint32_t shm_base = test_base(tag);
    uint64_t deadline;
    int exited = 0;
    int succeeded = 0;
    int seen = 0;
    int i;

    init_shared(shared);
    init_context(&ctx, shared, shm_base);
    cleanup_lock_file(shm_base);

    for (i = 0; i < TEST_CHILDREN; ++i)
    {
        children[i] = start_sender(&ctx, shared, slot, 1000U + (uint32_t)i, 1);
        if (children[i] < 0)
        {
            perror("fork");
            return -1;
        }
    }

    __sync_synchronize();
    shared->start = 1U;
    __sync_synchronize();
    deadline = monotonic_ms() + TEST_CASE_TIMEOUT_MS;

    while ((exited < TEST_CHILDREN) && (monotonic_ms() < deadline))
    {
        uint32_t seq = *slot_seq(shared, slot);
        uint32_t ack = *slot_ack(shared, slot);

        __sync_synchronize();
        if ((seq != 0U) && (seq != ack))
        {
            uint32_t marker = slot_marker(shared, slot);

            if (seen < TEST_CHILDREN)
            {
                seqs[seen] = seq;
                markers[seen] = marker;
                ++seen;
            }
            usleep(TEST_ACK_DELAY_US);
            acknowledge_slot(shared, slot, seq);
        }

        for (i = 0; i < TEST_CHILDREN; ++i)
        {
            int status;
            pid_t ret;

            if (children[i] <= 0)
            {
                continue;
            }
            ret = waitpid(children[i], &status, WNOHANG);
            if (ret == children[i])
            {
                ++exited;
                if (WIFEXITED(status) && (WEXITSTATUS(status) == 0))
                {
                    ++succeeded;
                }
                children[i] = 0;
            }
        }
        usleep(500U);
    }

    for (i = 0; i < TEST_CHILDREN; ++i)
    {
        int status;

        if (children[i] > 0)
        {
            (void)kill(children[i], SIGKILL);
            (void)waitpid(children[i], &status, 0);
        }
    }
    cleanup_lock_file(shm_base);

    if ((seen != TEST_CHILDREN) || (succeeded != TEST_CHILDREN))
    {
        fprintf(stderr,
                "slot %d race reproduced: observed=%d/%d successful=%d/%d\n",
                slot, seen, TEST_CHILDREN, succeeded, TEST_CHILDREN);
        return -1;
    }

    for (i = 0; i < TEST_CHILDREN; ++i)
    {
        int j;
        int marker_ok = 0;

        for (j = 0; j < TEST_CHILDREN; ++j)
        {
            if (markers[i] == 1000U + (uint32_t)j)
            {
                marker_ok = 1;
            }
            if ((j < i) && (seqs[j] == seqs[i]))
            {
                fprintf(stderr, "slot %d reused seq %u\n", slot, seqs[i]);
                return -1;
            }
            if ((j < i) && (markers[j] == markers[i]))
            {
                fprintf(stderr, "slot %d delivered marker %u more than once\n",
                        slot, markers[i]);
                return -1;
            }
        }
        if (marker_ok == 0)
        {
            fprintf(stderr, "slot %d delivered corrupt marker %u\n", slot, markers[i]);
            return -1;
        }
    }

    return 0;
}

static int run_owner_death_case(struct test_shared *shared, unsigned int tag)
{
    struct rtpa_motor_context ctx;
    uint32_t shm_base = test_base(tag);
    uint32_t first_seq;
    uint32_t second_seq;
    pid_t owner;
    pid_t recovery;
    int status;

    init_shared(shared);
    init_context(&ctx, shared, shm_base);
    cleanup_lock_file(shm_base);

    owner = start_sender(&ctx, shared, TEST_SLOT_STEPPER, 0x1111U, 0);
    if ((owner < 0) ||
        (wait_slot_pending(shared, TEST_SLOT_STEPPER, 300U, &first_seq) != 0))
    {
        fprintf(stderr, "owner did not publish first command\n");
        return -1;
    }

    if ((kill(owner, SIGKILL) != 0) || (waitpid(owner, &status, 0) != owner) ||
        !WIFSIGNALED(status) || (WTERMSIG(status) != SIGKILL))
    {
        fprintf(stderr, "owner process did not die from SIGKILL\n");
        cleanup_lock_file(shm_base);
        return -1;
    }
    recovery = start_sender(&ctx, shared, TEST_SLOT_STEPPER, 0x2222U, 0);
    if (recovery < 0)
    {
        perror("fork");
        return -1;
    }

    usleep(50000U);
    if (*slot_seq(shared, TEST_SLOT_STEPPER) != first_seq)
    {
        fprintf(stderr, "recovery sender overwrote unacknowledged seq %u\n", first_seq);
        (void)kill(recovery, SIGKILL);
        (void)waitpid(recovery, &status, 0);
        cleanup_lock_file(shm_base);
        return -1;
    }

    acknowledge_slot(shared, TEST_SLOT_STEPPER, first_seq);
    if (wait_slot_pending(shared, TEST_SLOT_STEPPER, 500U, &second_seq) != 0)
    {
        fprintf(stderr, "recovery sender did not publish after dead owner ACK\n");
        (void)kill(recovery, SIGKILL);
        (void)waitpid(recovery, &status, 0);
        cleanup_lock_file(shm_base);
        return -1;
    }
    if ((second_seq == first_seq) ||
        (slot_marker(shared, TEST_SLOT_STEPPER) != 0x2222U))
    {
        fprintf(stderr, "recovery sender reused seq or delivered wrong command\n");
        (void)kill(recovery, SIGKILL);
        (void)waitpid(recovery, &status, 0);
        cleanup_lock_file(shm_base);
        return -1;
    }

    acknowledge_slot(shared, TEST_SLOT_STEPPER, second_seq);
    status = wait_sender(recovery, 500U);
    cleanup_lock_file(shm_base);
    return status;
}

static int run_wait_outside_lock_case(struct test_shared *shared, unsigned int tag)
{
    struct rtpa_motor_context ctx;
    uint32_t shm_base = test_base(tag);
    uint32_t stepper_seq;
    uint32_t gimbal_seq;
    pid_t stepper;
    pid_t gimbal;
    int ret = 0;

    init_shared(shared);
    init_context(&ctx, shared, shm_base);
    cleanup_lock_file(shm_base);

    stepper = start_sender(&ctx, shared, TEST_SLOT_STEPPER, 0x3333U, 0);
    if ((stepper < 0) ||
        (wait_slot_pending(shared, TEST_SLOT_STEPPER, 300U, &stepper_seq) != 0))
    {
        fprintf(stderr, "stepper sender did not publish delayed command\n");
        return -1;
    }

    gimbal = start_sender(&ctx, shared, TEST_SLOT_GIMBAL, 0x4444U, 0);
    if ((gimbal < 0) ||
        (wait_slot_pending(shared, TEST_SLOT_GIMBAL, 150U, &gimbal_seq) != 0))
    {
        fprintf(stderr, "gimbal publication was blocked by stepper ACK wait\n");
        ret = -1;
    }
    else
    {
        acknowledge_slot(shared, TEST_SLOT_GIMBAL, gimbal_seq);
    }

    acknowledge_slot(shared, TEST_SLOT_STEPPER, stepper_seq);
    if (wait_sender(stepper, 500U) != 0)
    {
        ret = -1;
    }
    if (wait_sender(gimbal, 500U) != 0)
    {
        ret = -1;
    }
    cleanup_lock_file(shm_base);
    return ret;
}

static int run_same_slot_wait_outside_lock_case(struct test_shared *shared,
                                                enum test_slot slot,
                                                unsigned int tag)
{
    struct rtpa_motor_context ctx;
    uint32_t shm_base = test_base(tag);
    uint32_t seq;
    pid_t sender;
    int ret = 0;

    init_shared(shared);
    init_context(&ctx, shared, shm_base);
    cleanup_lock_file(shm_base);

    sender = start_sender(&ctx, shared, slot, 0x5000U + (uint32_t)slot, 0);
    if ((sender < 0) || (wait_slot_pending(shared, slot, 300U, &seq) != 0))
    {
        fprintf(stderr, "slot %d sender did not publish delayed command\n", slot);
        return -1;
    }
    if (!same_slot_lock_is_available(shm_base, slot))
    {
        fprintf(stderr, "slot %d held its OFD lock while waiting for ACK\n", slot);
        ret = -1;
    }

    acknowledge_slot(shared, slot, seq);
    if (wait_sender(sender, 500U) != 0)
    {
        ret = -1;
    }
    cleanup_lock_file(shm_base);
    return ret;
}

int main(void)
{
    struct test_shared *shared = mmap(NULL, sizeof(*shared),
                                      PROT_READ | PROT_WRITE,
                                      MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    int ret = 0;

    if (shared == MAP_FAILED)
    {
        perror("mmap");
        return 1;
    }

    if (run_concurrent_case(shared, TEST_SLOT_STEPPER, 1U) != 0)
    {
        ret = 1;
    }
    if (run_concurrent_case(shared, TEST_SLOT_GIMBAL, 2U) != 0)
    {
        ret = 1;
    }
    if (run_concurrent_case(shared, TEST_SLOT_LINKAGE, 3U) != 0)
    {
        ret = 1;
    }
    if (run_owner_death_case(shared, 4U) != 0)
    {
        ret = 1;
    }
    if (run_wait_outside_lock_case(shared, 5U) != 0)
    {
        ret = 1;
    }
    if (run_same_slot_wait_outside_lock_case(shared, TEST_SLOT_STEPPER, 6U) != 0)
    {
        ret = 1;
    }
    if (run_same_slot_wait_outside_lock_case(shared, TEST_SLOT_GIMBAL, 7U) != 0)
    {
        ret = 1;
    }
    if (run_same_slot_wait_outside_lock_case(shared, TEST_SLOT_LINKAGE, 8U) != 0)
    {
        ret = 1;
    }

    (void)munmap(shared, sizeof(*shared));
    if (ret == 0)
    {
        puts("RTPA motor cross-process command-slot tests passed.");
    }
    return ret;
}
