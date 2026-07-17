#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define RTPA_STEPPER_LOCK_PATH "/tmp/rtpa_motor_process_lock_test.stepper.lock"
#define RTPA_GIMBAL_LOCK_PATH  "/tmp/rtpa_motor_process_lock_test.gimbal.lock"
#define RTPA_LINKAGE_LOCK_PATH "/tmp/rtpa_motor_process_lock_test.linkage.lock"

static void test_sync_synchronize(void);
static uint64_t test_monotonic_ms(void);
static int test_fcntl(int fd, int command, ...);

#define __sync_synchronize test_sync_synchronize
#define fcntl test_fcntl
#include "../tools/rtpa_motor.c"
#undef fcntl
#undef __sync_synchronize

#define TEST_CHILD_COUNT       2U
#define TEST_COMMAND_TIMEOUT_MS 1000U
#define TEST_PARENT_TIMEOUT_MS  2000U
#define TEST_THREAD_SYNC_TIMEOUT_MS 1000U

enum test_channel
{
    TEST_STEPPER = 0,
    TEST_GIMBAL,
    TEST_LINKAGE,
};

struct test_shared_state
{
    pthread_barrier_t start_barrier;
    volatile uint32_t waiting_mask;
    volatile uint32_t done_mask;
    volatile uint32_t lock_holder_ready;
    volatile uint32_t lock_holder_release;
    volatile int child_result[TEST_CHILD_COUNT];
    volatile uint32_t thread_lock_attempt_mask;
    volatile uint32_t thread_sync_failed;
    volatile uint32_t thread_done_mask;
    volatile int thread_result[TEST_CHILD_COUNT];
    struct rtpa_shm_header header;
    struct rtpa_stepper_block stepper;
    struct rtpa_gimbal_block gimbal;
    struct rtpa_linkage_block linkage;
};

static struct test_shared_state *g_shared;
static int g_child_index = -1;
static uint32_t g_child_barrier_count;
static _Thread_local int g_thread_index = -1;
static _Thread_local int g_thread_lock_attempted;

static void fail(const char *test_name, const char *message)
{
    fprintf(stderr, "FAIL %s: %s\n", test_name, message);
    exit(EXIT_FAILURE);
}

static uint64_t test_monotonic_ms(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
    {
        perror("clock_gettime");
        exit(EXIT_FAILURE);
    }
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static void test_sync_synchronize(void)
{
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if ((g_shared != NULL) && (g_child_index >= 0))
    {
        ++g_child_barrier_count;
        if (g_child_barrier_count == 3U)
        {
            (void)__atomic_fetch_or(&g_shared->waiting_mask,
                                    1U << (uint32_t)g_child_index,
                                    __ATOMIC_SEQ_CST);
        }
    }
}

static int test_fcntl(int fd, int command, ...)
{
    va_list ap;
    void *argument;

    va_start(ap, command);
    argument = va_arg(ap, void *);
    va_end(ap);

    if ((g_shared != NULL) && (g_thread_index >= 0) &&
        (command == F_OFD_SETLK) &&
        (((struct flock *)argument)->l_type == F_WRLCK) &&
        !g_thread_lock_attempted)
    {
        uint64_t deadline = test_monotonic_ms() + TEST_THREAD_SYNC_TIMEOUT_MS;

        g_thread_lock_attempted = 1;
        (void)__atomic_fetch_or(&g_shared->thread_lock_attempt_mask,
                                1U << (uint32_t)g_thread_index,
                                __ATOMIC_SEQ_CST);
        while ((__atomic_load_n(&g_shared->thread_lock_attempt_mask,
                                __ATOMIC_SEQ_CST) != 3U) &&
               (test_monotonic_ms() < deadline))
        {
            sched_yield();
        }
        if (__atomic_load_n(&g_shared->thread_lock_attempt_mask,
                            __ATOMIC_SEQ_CST) != 3U)
        {
            __atomic_store_n(&g_shared->thread_sync_failed, 1U, __ATOMIC_SEQ_CST);
        }
    }
    return fcntl(fd, command, argument);
}

static void remove_lock_artifact(const char *path)
{
    (void)unlink(path);
    (void)rmdir(path);
}

static const char *channel_name(enum test_channel channel)
{
    switch (channel)
    {
        case TEST_STEPPER:
            return "stepper";
        case TEST_GIMBAL:
            return "gimbal";
        case TEST_LINKAGE:
            return "linkage";
        default:
            return "unknown";
    }
}

static const char *channel_lock_path(enum test_channel channel)
{
    switch (channel)
    {
        case TEST_STEPPER:
            return RTPA_STEPPER_LOCK_PATH;
        case TEST_GIMBAL:
            return RTPA_GIMBAL_LOCK_PATH;
        case TEST_LINKAGE:
            return RTPA_LINKAGE_LOCK_PATH;
        default:
            return NULL;
    }
}

static void initialize_shared_blocks(void)
{
    memset(&g_shared->header, 0, sizeof(g_shared->header));
    memset(&g_shared->stepper, 0, sizeof(g_shared->stepper));
    memset(&g_shared->gimbal, 0, sizeof(g_shared->gimbal));
    memset(&g_shared->linkage, 0, sizeof(g_shared->linkage));

    g_shared->header.magic = RTPA_SHM_MAGIC;
    g_shared->header.version = RTPA_ABI_VERSION;

    g_shared->stepper.magic = RTPA_STEPPER_MAGIC;
    g_shared->stepper.version = RTPA_STEPPER_VERSION;
    g_shared->stepper.size = RTPA_STEPPER_SIZE;

    g_shared->gimbal.magic = RTPA_GIMBAL_MAGIC;
    g_shared->gimbal.version = RTPA_GIMBAL_VERSION;
    g_shared->gimbal.size = RTPA_GIMBAL_SIZE;

    g_shared->linkage.magic = RTPA_LINKAGE_MAGIC;
    g_shared->linkage.version = RTPA_LINKAGE_VERSION;
    g_shared->linkage.size = RTPA_LINKAGE_SIZE;
    g_shared->linkage.status.magic = RTPA_LINKAGE_MAGIC;
    g_shared->linkage.status.version = RTPA_LINKAGE_VERSION;
    g_shared->linkage.status.size = RTPA_LINKAGE_STATUS_SIZE;
    g_shared->linkage.status.task_type = RTPA_LINKAGE_TASK_NONE;
    g_shared->linkage.status.task_state = RTPA_LINKAGE_STATE_IDLE;
    g_shared->linkage.status.update_seq = 0U;
}

static void initialize_context(struct rtpa_motor_context *ctx)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->timeout_ms = TEST_COMMAND_TIMEOUT_MS;
    ctx->header = &g_shared->header;
    ctx->stepper = &g_shared->stepper;
    ctx->gimbal = &g_shared->gimbal;
    ctx->linkage = &g_shared->linkage;
}

static uint32_t channel_seq(enum test_channel channel)
{
    switch (channel)
    {
        case TEST_STEPPER:
            return g_shared->stepper.cmd.seq;
        case TEST_GIMBAL:
            return g_shared->gimbal.cmd.seq;
        case TEST_LINKAGE:
            return g_shared->linkage.cmd.seq;
        default:
            return 0U;
    }
}

static uint32_t channel_ack(enum test_channel channel)
{
    switch (channel)
    {
        case TEST_STEPPER:
            return g_shared->stepper.cmd.ack;
        case TEST_GIMBAL:
            return g_shared->gimbal.cmd.ack;
        case TEST_LINKAGE:
            return g_shared->linkage.cmd.ack;
        default:
            return 0U;
    }
}

static uint32_t channel_cmd(enum test_channel channel)
{
    switch (channel)
    {
        case TEST_STEPPER:
            return g_shared->stepper.cmd.cmd;
        case TEST_GIMBAL:
            return g_shared->gimbal.cmd.cmd;
        case TEST_LINKAGE:
            return g_shared->linkage.cmd.cmd;
        default:
            return 0U;
    }
}

static void acknowledge_current_command(enum test_channel channel)
{
    uint32_t seq = channel_seq(channel);

    switch (channel)
    {
        case TEST_STEPPER:
            g_shared->stepper.cmd.result = RTPA_STEPPER_RESULT_OK;
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            g_shared->stepper.cmd.ack = seq;
            break;
        case TEST_GIMBAL:
            g_shared->gimbal.cmd.result = RTPA_GIMBAL_RESULT_OK;
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            g_shared->gimbal.cmd.ack = seq;
            break;
        case TEST_LINKAGE:
            g_shared->linkage.cmd.result = RTPA_LINKAGE_RESULT_OK;
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            g_shared->linkage.cmd.ack = seq;
            break;
        default:
            break;
    }
}

static int invoke_transaction(enum test_channel channel, uint32_t child_index)
{
    struct rtpa_motor_context ctx;

    initialize_context(&ctx);
    switch (channel)
    {
        case TEST_STEPPER:
        {
            struct rtpa_stepper_cmd req;
            memset(&req, 0, sizeof(req));
            req.cmd = (child_index == 0U) ? RTPA_STEPPER_CMD_STOP : RTPA_STEPPER_CMD_ENABLE;
            req.motor = child_index;
            req.timeout_ms = TEST_COMMAND_TIMEOUT_MS;
            return send_cmd(&ctx, &req);
        }
        case TEST_GIMBAL:
        {
            struct rtpa_gimbal_cmd req;
            memset(&req, 0, sizeof(req));
            req.cmd = (child_index == 0U) ? RTPA_GIMBAL_CMD_STOP : RTPA_GIMBAL_CMD_READ_ANGLE;
            req.axis = child_index;
            req.timeout_ms = TEST_COMMAND_TIMEOUT_MS;
            return send_gimbal_cmd(&ctx, &req);
        }
        case TEST_LINKAGE:
        {
            struct rtpa_linkage_cmd req;
            memset(&req, 0, sizeof(req));
            req.cmd = (child_index == 0U) ? RTPA_LINKAGE_CMD_ABORT : RTPA_LINKAGE_CMD_CAPTURE_DONE;
            req.capture_done_seq = child_index;
            req.timeout_ms = TEST_COMMAND_TIMEOUT_MS;
            return send_linkage_cmd(&ctx, &req);
        }
        default:
            return -EINVAL;
    }
}

static int test_lock_set(int fd, short type)
{
    struct flock fl;

    memset(&fl, 0, sizeof(fl));
    fl.l_type = type;
    fl.l_whence = SEEK_SET;
    return fcntl(fd, F_OFD_SETLK, &fl);
}

static int lock_is_held(const char *path)
{
    int fd;
    int held;

    fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0)
    {
        if (errno == ENOENT)
        {
            return 0;
        }
        perror("open lock for OFD probe");
        exit(EXIT_FAILURE);
    }

    if (test_lock_set(fd, F_WRLCK) == 0)
    {
        held = 0;
        (void)test_lock_set(fd, F_UNLCK);
    }
    else if ((errno == EACCES) || (errno == EAGAIN))
    {
        held = 1;
    }
    else
    {
        perror("OFD lock probe");
        close(fd);
        exit(EXIT_FAILURE);
    }
    close(fd);
    return held;
}

static void wait_for_mask(const char *test_name, volatile uint32_t *value,
                          uint32_t expected_mask)
{
    uint64_t deadline = test_monotonic_ms() + TEST_PARENT_TIMEOUT_MS;

    while (((__atomic_load_n(value, __ATOMIC_SEQ_CST) & expected_mask) != expected_mask) &&
           (test_monotonic_ms() < deadline))
    {
        sched_yield();
    }
    if ((__atomic_load_n(value, __ATOMIC_SEQ_CST) & expected_mask) != expected_mask)
    {
        fail(test_name, "condition barrier timed out");
    }
}

static void child_main(enum test_channel channel, uint32_t child_index)
{
    int barrier_result;
    int ret;

    g_child_index = (int)child_index;
    g_child_barrier_count = 0U;
    barrier_result = pthread_barrier_wait(&g_shared->start_barrier);
    if ((barrier_result != 0) && (barrier_result != PTHREAD_BARRIER_SERIAL_THREAD))
    {
        _exit(120);
    }

    ret = invoke_transaction(channel, child_index);
    g_shared->child_result[child_index] = ret;
    (void)__atomic_fetch_or(&g_shared->done_mask, 1U << child_index, __ATOMIC_SEQ_CST);
    _exit(0);
}

struct thread_sender_args
{
    enum test_channel channel;
    uint32_t index;
};

static void *thread_main(void *opaque)
{
    struct thread_sender_args *args = (struct thread_sender_args *)opaque;
    int barrier_result;
    int ret;

    g_thread_index = (int)args->index;
    g_thread_lock_attempted = 0;
    barrier_result = pthread_barrier_wait(&g_shared->start_barrier);
    if ((barrier_result != 0) && (barrier_result != PTHREAD_BARRIER_SERIAL_THREAD))
    {
        g_shared->thread_result[args->index] = -EIO;
    }
    else
    {
        ret = invoke_transaction(args->channel, args->index);
        g_shared->thread_result[args->index] = ret;
    }
    (void)__atomic_fetch_or(&g_shared->thread_done_mask,
                            1U << args->index,
                            __ATOMIC_SEQ_CST);
    g_thread_index = -1;
    return NULL;
}

static void run_concurrent_thread_test(enum test_channel channel)
{
    const char *name = channel_name(channel);
    const char *lock_path = channel_lock_path(channel);
    struct thread_sender_args args[TEST_CHILD_COUNT];
    pthread_t threads[TEST_CHILD_COUNT];
    uint32_t acked_seq[TEST_CHILD_COUNT] = {0U, 0U};
    uint32_t ack_count = 0U;
    uint64_t deadline;
    uint32_t i;

    remove_lock_artifact(lock_path);
    initialize_shared_blocks();
    g_shared->thread_lock_attempt_mask = 0U;
    g_shared->thread_sync_failed = 0U;
    g_shared->thread_done_mask = 0U;
    for (i = 0U; i < TEST_CHILD_COUNT; ++i)
    {
        g_shared->thread_result[i] = INT32_MIN;
        args[i].channel = channel;
        args[i].index = i;
    }

    if (pthread_barrier_init(&g_shared->start_barrier, NULL, TEST_CHILD_COUNT) != 0)
    {
        fail(name, "could not initialize thread barrier");
    }
    for (i = 0U; i < TEST_CHILD_COUNT; ++i)
    {
        if (pthread_create(&threads[i], NULL, thread_main, &args[i]) != 0)
        {
            fail(name, "pthread_create failed");
        }
    }

    deadline = test_monotonic_ms() + TEST_PARENT_TIMEOUT_MS;
    while ((__atomic_load_n(&g_shared->thread_done_mask, __ATOMIC_SEQ_CST) != 3U) &&
           (test_monotonic_ms() < deadline))
    {
        uint32_t seq = channel_seq(channel);
        uint32_t ack = channel_ack(channel);

        if ((seq != 0U) && (seq != ack))
        {
            if (ack_count < TEST_CHILD_COUNT)
            {
                acked_seq[ack_count] = seq;
                ++ack_count;
            }
            acknowledge_current_command(channel);
        }
        sched_yield();
    }

    for (i = 0U; i < TEST_CHILD_COUNT; ++i)
    {
        if (pthread_join(threads[i], NULL) != 0)
        {
            fail(name, "pthread_join failed");
        }
    }
    (void)pthread_barrier_destroy(&g_shared->start_barrier);

    if (__atomic_load_n(&g_shared->thread_done_mask, __ATOMIC_SEQ_CST) != 3U)
    {
        fail(name, "threads did not complete before deadline");
    }
    if ((__atomic_load_n(&g_shared->thread_lock_attempt_mask, __ATOMIC_SEQ_CST) != 3U) ||
        (__atomic_load_n(&g_shared->thread_sync_failed, __ATOMIC_SEQ_CST) != 0U))
    {
        fail(name, "threads did not rendezvous before their first OFD lock attempts");
    }
    if ((g_shared->thread_result[0] != 0) || (g_shared->thread_result[1] != 0))
    {
        fail(name, "one thread lost its ACK binding");
    }
    if ((ack_count != 2U) || (acked_seq[0] != 1U) || (acked_seq[1] != 2U) ||
        (channel_seq(channel) != 2U) || (channel_ack(channel) != 2U))
    {
        fail(name, "threads did not receive distinct ordered sequences");
    }

    remove_lock_artifact(lock_path);
    printf("PASS %s concurrent threads\n", name);
}

static void run_concurrent_transaction_test(enum test_channel channel)
{
    const char *name = channel_name(channel);
    const char *lock_path = channel_lock_path(channel);
    pthread_barrierattr_t attr;
    pid_t children[TEST_CHILD_COUNT];
    uint32_t acked_seq[TEST_CHILD_COUNT] = {0U, 0U};
    uint32_t ack_count = 0U;
    uint64_t deadline;
    uint32_t i;

    remove_lock_artifact(lock_path);
    initialize_shared_blocks();
    g_shared->waiting_mask = 0U;
    g_shared->done_mask = 0U;
    for (i = 0U; i < TEST_CHILD_COUNT; ++i)
    {
        g_shared->child_result[i] = INT32_MIN;
    }

    if ((pthread_barrierattr_init(&attr) != 0) ||
        (pthread_barrierattr_setpshared(&attr, PTHREAD_PROCESS_SHARED) != 0) ||
        (pthread_barrier_init(&g_shared->start_barrier, &attr, TEST_CHILD_COUNT) != 0))
    {
        fail(name, "could not initialize process-shared barrier");
    }
    (void)pthread_barrierattr_destroy(&attr);

    for (i = 0U; i < TEST_CHILD_COUNT; ++i)
    {
        children[i] = fork();
        if (children[i] < 0)
        {
            fail(name, "fork failed");
        }
        if (children[i] == 0)
        {
            child_main(channel, i);
        }
    }

    wait_for_mask(name, &g_shared->waiting_mask, 1U);
    if (!lock_is_held(lock_path))
    {
        wait_for_mask(name, &g_shared->waiting_mask, 3U);
    }

    deadline = test_monotonic_ms() + TEST_PARENT_TIMEOUT_MS;
    while ((__atomic_load_n(&g_shared->done_mask, __ATOMIC_SEQ_CST) != 3U) &&
           (test_monotonic_ms() < deadline))
    {
        uint32_t seq = channel_seq(channel);
        uint32_t ack = channel_ack(channel);

        if ((seq != 0U) && (seq != ack))
        {
            if (ack_count < TEST_CHILD_COUNT)
            {
                acked_seq[ack_count] = seq;
                ++ack_count;
            }
            acknowledge_current_command(channel);
        }
        sched_yield();
    }

    for (i = 0U; i < TEST_CHILD_COUNT; ++i)
    {
        int status = 0;
        if (waitpid(children[i], &status, 0) != children[i])
        {
            fail(name, "waitpid failed");
        }
        if (!WIFEXITED(status) || (WEXITSTATUS(status) != 0))
        {
            fail(name, "child process failed");
        }
    }
    (void)pthread_barrier_destroy(&g_shared->start_barrier);

    if (__atomic_load_n(&g_shared->done_mask, __ATOMIC_SEQ_CST) != 3U)
    {
        fail(name, "children did not complete before deadline");
    }
    if ((g_shared->child_result[0] != 0) || (g_shared->child_result[1] != 0))
    {
        fail(name, "one transaction lost its ACK binding");
    }
    if ((ack_count != 2U) || (acked_seq[0] != 1U) || (acked_seq[1] != 2U) ||
        (channel_seq(channel) != 2U) || (channel_ack(channel) != 2U))
    {
        fail(name, "transactions did not receive distinct ordered sequences");
    }

    remove_lock_artifact(lock_path);
    printf("PASS %s concurrent transactions\n", name);
}

static int invoke_lock_failure(enum test_channel channel, struct rtpa_motor_context *ctx)
{
    switch (channel)
    {
        case TEST_STEPPER:
        {
            struct rtpa_stepper_cmd req;
            memset(&req, 0, sizeof(req));
            req.cmd = RTPA_STEPPER_CMD_STOP;
            req.timeout_ms = 5U;
            return send_cmd(ctx, &req);
        }
        case TEST_GIMBAL:
        {
            struct rtpa_gimbal_cmd req;
            memset(&req, 0, sizeof(req));
            req.cmd = RTPA_GIMBAL_CMD_STOP;
            req.timeout_ms = 5U;
            return send_gimbal_cmd(ctx, &req);
        }
        case TEST_LINKAGE:
        {
            struct rtpa_linkage_cmd req;
            memset(&req, 0, sizeof(req));
            req.cmd = RTPA_LINKAGE_CMD_ABORT;
            req.timeout_ms = 5U;
            return send_linkage_cmd(ctx, &req);
        }
        default:
            return -EINVAL;
    }
}

static void set_channel_markers(enum test_channel channel, uint32_t seq, uint32_t cmd)
{
    switch (channel)
    {
        case TEST_STEPPER:
            g_shared->stepper.cmd.seq = seq;
            g_shared->stepper.cmd.ack = seq;
            g_shared->stepper.cmd.cmd = cmd;
            break;
        case TEST_GIMBAL:
            g_shared->gimbal.cmd.seq = seq;
            g_shared->gimbal.cmd.ack = seq;
            g_shared->gimbal.cmd.cmd = cmd;
            break;
        case TEST_LINKAGE:
            g_shared->linkage.cmd.seq = seq;
            g_shared->linkage.cmd.ack = seq;
            g_shared->linkage.cmd.cmd = cmd;
            break;
        default:
            break;
    }
}

static void run_lock_failure_test(enum test_channel channel)
{
    const char *name = channel_name(channel);
    const char *lock_path = channel_lock_path(channel);
    const uint32_t marker_seq = 41U;
    const uint32_t marker_cmd = 0xA5000000U + (uint32_t)channel;
    struct rtpa_motor_context ctx;
    int ret;

    remove_lock_artifact(lock_path);
    if (mkdir(lock_path, 0700) != 0)
    {
        fail(name, "could not create invalid lock-path directory");
    }

    initialize_shared_blocks();
    initialize_context(&ctx);
    set_channel_markers(channel, marker_seq, marker_cmd);
    ret = invoke_lock_failure(channel, &ctx);
    if (ret != -EISDIR)
    {
        fail(name, "lock-open failure did not propagate fail-closed");
    }
    if ((channel_seq(channel) != marker_seq) || (channel_ack(channel) != marker_seq) ||
        (channel_cmd(channel) != marker_cmd))
    {
        fail(name, "lock failure modified the shared command slot");
    }

    remove_lock_artifact(lock_path);
    printf("PASS %s lock failure is fail-closed\n", name);
}

static void lock_holder_main(const char *lock_path)
{
    int fd;

    fd = open(lock_path, O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (fd < 0)
    {
        _exit(121);
    }
    if (test_lock_set(fd, F_WRLCK) != 0)
    {
        close(fd);
        _exit(122);
    }

    __atomic_store_n(&g_shared->lock_holder_ready, 1U, __ATOMIC_SEQ_CST);
    while (__atomic_load_n(&g_shared->lock_holder_release, __ATOMIC_SEQ_CST) == 0U)
    {
        sched_yield();
    }

    (void)test_lock_set(fd, F_UNLCK);
    close(fd);
    _exit(0);
}

static void run_lock_contention_failure_test(enum test_channel channel)
{
    const char *name = channel_name(channel);
    const char *lock_path = channel_lock_path(channel);
    const uint32_t marker_seq = 73U;
    const uint32_t marker_cmd = 0x5A000000U + (uint32_t)channel;
    struct rtpa_motor_context ctx;
    pid_t holder;
    int status = 0;
    int ret;

    remove_lock_artifact(lock_path);
    initialize_shared_blocks();
    initialize_context(&ctx);
    set_channel_markers(channel, marker_seq, marker_cmd);
    g_shared->lock_holder_ready = 0U;
    g_shared->lock_holder_release = 0U;

    holder = fork();
    if (holder < 0)
    {
        fail(name, "could not fork lock holder");
    }
    if (holder == 0)
    {
        lock_holder_main(lock_path);
    }

    wait_for_mask(name, &g_shared->lock_holder_ready, 1U);
    ret = invoke_lock_failure(channel, &ctx);
    if (ret != -EBUSY)
    {
        fail(name, "contended OFD lock did not fail closed");
    }
    if ((channel_seq(channel) != marker_seq) || (channel_ack(channel) != marker_seq) ||
        (channel_cmd(channel) != marker_cmd))
    {
        fail(name, "lock contention modified the shared command slot");
    }

    __atomic_store_n(&g_shared->lock_holder_release, 1U, __ATOMIC_SEQ_CST);
    if ((waitpid(holder, &status, 0) != holder) || !WIFEXITED(status) ||
        (WEXITSTATUS(status) != 0))
    {
        fail(name, "lock holder child failed");
    }
    remove_lock_artifact(lock_path);
    printf("PASS %s lock contention is fail-closed\n", name);
}

static void run_status_without_lock_test(void)
{
    struct rtpa_motor_context ctx;
    struct rtpa_motor_status_snapshot stepper_status;
    struct rtpa_gimbal_status_snapshot gimbal_status;
    struct rtpa_linkage_status linkage_status;

    remove_lock_artifact(RTPA_STEPPER_LOCK_PATH);
    remove_lock_artifact(RTPA_GIMBAL_LOCK_PATH);
    remove_lock_artifact(RTPA_LINKAGE_LOCK_PATH);
    if ((mkdir(RTPA_STEPPER_LOCK_PATH, 0700) != 0) ||
        (mkdir(RTPA_GIMBAL_LOCK_PATH, 0700) != 0) ||
        (mkdir(RTPA_LINKAGE_LOCK_PATH, 0700) != 0))
    {
        fail("status", "could not create invalid lock-path directories");
    }

    initialize_shared_blocks();
    initialize_context(&ctx);
    g_child_index = -1;
    if ((rtpa_motor_get_status(&ctx, &stepper_status) != 0) ||
        (rtpa_gimbal_get_status(&ctx, &gimbal_status) != 0) ||
        (rtpa_linkage_get_status(&ctx, &linkage_status) != 0))
    {
        fail("status", "read-only status unexpectedly depends on command locks");
    }
    g_shared->linkage.status.task_type = RTPA_LINKAGE_TASK_NONE;
    g_shared->linkage.status.task_state = RTPA_LINKAGE_STATE_FAULT;
    g_shared->linkage.status.last_result = RTPA_LINKAGE_RESULT_HW_ERROR;
    g_shared->linkage.status.last_error = RTPA_LINKAGE_RESULT_HW_ERROR;
    g_shared->linkage.status.update_seq += 2U;
    if (rtpa_linkage_get_status(&ctx, &linkage_status) != 0)
    {
        fail("status", "NONE + FAULT linkage snapshot was rejected");
    }

    remove_lock_artifact(RTPA_STEPPER_LOCK_PATH);
    remove_lock_artifact(RTPA_GIMBAL_LOCK_PATH);
    remove_lock_artifact(RTPA_LINKAGE_LOCK_PATH);
    printf("PASS read-only status remains lock-free\n");
}

static int selected_channel(const char *name, enum test_channel *channel)
{
    if (strcmp(name, "stepper") == 0)
    {
        *channel = TEST_STEPPER;
        return 0;
    }
    if (strcmp(name, "gimbal") == 0)
    {
        *channel = TEST_GIMBAL;
        return 0;
    }
    if (strcmp(name, "linkage") == 0)
    {
        *channel = TEST_LINKAGE;
        return 0;
    }
    return -EINVAL;
}

int main(int argc, char **argv)
{
    enum test_channel channel;

    g_shared = mmap(NULL, sizeof(*g_shared), PROT_READ | PROT_WRITE,
                    MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (g_shared == MAP_FAILED)
    {
        perror("mmap");
        return EXIT_FAILURE;
    }
    memset(g_shared, 0, sizeof(*g_shared));

    if ((argc == 3) && (strcmp(argv[1], "thread") == 0))
    {
        if (selected_channel(argv[2], &channel) != 0)
        {
            fprintf(stderr, "unknown channel: %s\n", argv[2]);
            return EXIT_FAILURE;
        }
        run_concurrent_thread_test(channel);
    }
    else if (argc == 2)
    {
        if (selected_channel(argv[1], &channel) != 0)
        {
            fprintf(stderr, "unknown channel: %s\n", argv[1]);
            return EXIT_FAILURE;
        }
        run_concurrent_transaction_test(channel);
    }
    else if (argc == 1)
    {
        run_concurrent_thread_test(TEST_STEPPER);
        run_concurrent_thread_test(TEST_GIMBAL);
        run_concurrent_thread_test(TEST_LINKAGE);
        run_concurrent_transaction_test(TEST_STEPPER);
        run_concurrent_transaction_test(TEST_GIMBAL);
        run_concurrent_transaction_test(TEST_LINKAGE);
        run_lock_failure_test(TEST_STEPPER);
        run_lock_failure_test(TEST_GIMBAL);
        run_lock_failure_test(TEST_LINKAGE);
        run_lock_contention_failure_test(TEST_STEPPER);
        run_lock_contention_failure_test(TEST_GIMBAL);
        run_lock_contention_failure_test(TEST_LINKAGE);
        run_status_without_lock_test();
    }
    else
    {
        fprintf(stderr,
                "usage: %s [stepper|gimbal|linkage|thread <stepper|gimbal|linkage>]\n",
                argv[0]);
        return EXIT_FAILURE;
    }

    if (munmap(g_shared, sizeof(*g_shared)) != 0)
    {
        perror("munmap");
        return EXIT_FAILURE;
    }
    puts("rtpa_motor process-lock tests passed.");
    return EXIT_SUCCESS;
}
