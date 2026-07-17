/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "rtpa_motor.h"

#define RTPA_MOTOR_DEFAULT_TIMEOUT_MS 2000U
#define RTPA_MOTOR_DEFAULT_MOTION_TIMEOUT_MS 30000U
#define RTPA_MOTOR_POLL_US           1000U
#define RTPA_MOTOR_SCALE_PPM_DEFAULT 1000000U
#define RTPA_MOTOR_SCALE_PPM_MIN     100000U
#define RTPA_MOTOR_SCALE_PPM_MAX     10000000U
#define RTPA_MOTOR_CAL_JSON_MAX      65536U
#define RTPA_MSH_LOCK_PATH           "/tmp/rtpa_msh.lock"
#define RTPA_LINKAGE_SNAPSHOT_RETRIES 8U
#define RTPA_STEPPER_LOCK_PATH_FMT   "/tmp/rtpa_motor_cmd_stepper_%08" PRIx32 ".lock"
#define RTPA_GIMBAL_LOCK_PATH_FMT    "/tmp/rtpa_motor_cmd_gimbal_%08" PRIx32 ".lock"
#define RTPA_LINKAGE_LOCK_PATH_FMT   "/tmp/rtpa_motor_cmd_linkage_%08" PRIx32 ".lock"
#define RTPA_CMD_LOCK_MAGIC          0x4B4C4D52U /* RMLK */
#define RTPA_CMD_LOCK_VERSION        1U
#define RTPA_CMD_LOCK_RETRY_US       1000U
#define RTPA_CMD_LOCK_CLEANUP_MS     1000U

enum rtpa_cmd_slot
{
    RTPA_CMD_SLOT_STEPPER = 0,
    RTPA_CMD_SLOT_GIMBAL,
    RTPA_CMD_SLOT_LINKAGE,
    RTPA_CMD_SLOT_COUNT,
};

struct rtpa_cmd_owner
{
    int32_t pid;
    uint32_t seq;
    uint64_t start_time;
};

struct rtpa_cmd_lock_state
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    uint32_t reserved;
    struct rtpa_cmd_owner owners[RTPA_CMD_SLOT_COUNT];
};

struct rtpa_cmd_lock
{
    int fd;
    enum rtpa_cmd_slot slot;
    uint64_t deadline_ms;
    uint64_t owner_start_time;
    struct rtpa_cmd_lock_state state;
};

struct rtpa_cmd_response
{
    uint32_t result;
    uint32_t param_len;
    uint32_t param_value;
};

_Static_assert(sizeof(struct rtpa_cmd_lock_state) == 64U,
               "RTPA command lock state size must stay stable");

struct rtpa_motor_context
{
    int fd;
    uint32_t shm_base;
    size_t shm_size;
    uint32_t timeout_ms;
    uint32_t can_bitrate;
    struct rtpa_motor_calibration calibration;
    volatile uint8_t *base;
    volatile struct rtpa_shm_header *header;
    volatile struct rtpa_stepper_block *stepper;
    volatile struct rtpa_gimbal_block *gimbal;
    volatile struct rtpa_msh_block *msh;
    volatile struct rtpa_linkage_block *linkage;
};

static uint64_t monotonic_ms(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
    {
        return 0U;
    }

    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static void rtpa_barrier(void)
{
    __sync_synchronize();
}

static void rtpa_volatile_memzero(volatile void *dst, uint32_t len)
{
    volatile uint8_t *out = (volatile uint8_t *)dst;
    uint32_t i;

    for (i = 0U; i < len; ++i)
    {
        out[i] = 0U;
    }
}

static void rtpa_volatile_memcpy_to(volatile void *dst, const void *src, uint32_t len)
{
    volatile uint8_t *out = (volatile uint8_t *)dst;
    const uint8_t *in = (const uint8_t *)src;
    uint32_t i;

    for (i = 0U; i < len; ++i)
    {
        out[i] = in[i];
    }
}

static void rtpa_volatile_memcpy_from(void *dst, const volatile void *src, uint32_t len)
{
    uint8_t *out = (uint8_t *)dst;
    const volatile uint8_t *in = (const volatile uint8_t *)src;
    uint32_t i;

    for (i = 0U; i < len; ++i)
    {
        out[i] = in[i];
    }
}

static int rtpa_proc_identity(pid_t pid, uint64_t *start_time, char *state)
{
    char path[64];
    char buffer[512];
    char *cursor;
    char *end;
    ssize_t len;
    uint64_t value;
    unsigned int field;
    int fd;

    if ((pid <= 0) || (start_time == NULL))
    {
        return -EINVAL;
    }

    if (snprintf(path, sizeof(path), "/proc/%ld/stat", (long)pid) >= (int)sizeof(path))
    {
        return -ENAMETOOLONG;
    }

    fd = open(path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0)
    {
        return -errno;
    }
    do
    {
        len = read(fd, buffer, sizeof(buffer) - 1U);
    } while ((len < 0) && (errno == EINTR));
    close(fd);
    if (len <= 0)
    {
        return (len == 0) ? -EPROTO : -errno;
    }
    buffer[len] = '\0';

    cursor = strrchr(buffer, ')');
    if ((cursor == NULL) || (cursor[1] != ' ') || (cursor[2] == '\0'))
    {
        return -EPROTO;
    }
    cursor += 2;
    if (state != NULL)
    {
        *state = *cursor;
    }

    for (field = 3U; field < 22U; ++field)
    {
        cursor = strchr(cursor, ' ');
        if (cursor == NULL)
        {
            return -EPROTO;
        }
        do
        {
            ++cursor;
        } while (*cursor == ' ');
    }

    errno = 0;
    value = strtoull(cursor, &end, 10);
    if ((errno != 0) || (end == cursor))
    {
        return -EPROTO;
    }
    *start_time = value;
    return 0;
}

static bool rtpa_cmd_owner_alive(const struct rtpa_cmd_owner *owner)
{
    uint64_t start_time;
    char state = '\0';
    int ret;

    if ((owner == NULL) || (owner->pid <= 0) || (owner->start_time == 0U))
    {
        return true;
    }

    ret = rtpa_proc_identity((pid_t)owner->pid, &start_time, &state);
    if (ret == 0)
    {
        if ((state == 'Z') || (state == 'X'))
        {
            return false;
        }
        return owner->start_time == start_time;
    }

    if ((ret == -ENOENT) || (ret == -ESRCH))
    {
        return false;
    }
    return true;
}

static bool rtpa_cmd_owner_matches(const struct rtpa_cmd_owner *owner,
                                   uint64_t owner_start_time)
{
    if ((owner == NULL) || (owner->pid != (int32_t)getpid()))
    {
        return false;
    }
    return (owner->start_time != 0U) && (owner_start_time != 0U) &&
           (owner->start_time == owner_start_time);
}

static int rtpa_cmd_lock_path(const struct rtpa_motor_context *ctx,
                              enum rtpa_cmd_slot slot,
                              char *path,
                              size_t path_size)
{
    int len;

    (void)ctx;
    switch (slot)
    {
        case RTPA_CMD_SLOT_STEPPER:
#ifdef RTPA_STEPPER_LOCK_PATH
            len = snprintf(path, path_size, "%s", RTPA_STEPPER_LOCK_PATH);
#else
            len = snprintf(path, path_size, RTPA_STEPPER_LOCK_PATH_FMT, ctx->shm_base);
#endif
            break;
        case RTPA_CMD_SLOT_GIMBAL:
#ifdef RTPA_GIMBAL_LOCK_PATH
            len = snprintf(path, path_size, "%s", RTPA_GIMBAL_LOCK_PATH);
#else
            len = snprintf(path, path_size, RTPA_GIMBAL_LOCK_PATH_FMT, ctx->shm_base);
#endif
            break;
        case RTPA_CMD_SLOT_LINKAGE:
#ifdef RTPA_LINKAGE_LOCK_PATH
            len = snprintf(path, path_size, "%s", RTPA_LINKAGE_LOCK_PATH);
#else
            len = snprintf(path, path_size, RTPA_LINKAGE_LOCK_PATH_FMT, ctx->shm_base);
#endif
            break;
        case RTPA_CMD_SLOT_COUNT:
            return -EINVAL;
    }

    return ((len < 0) || ((size_t)len >= path_size)) ? -ENAMETOOLONG : 0;
}

static int rtpa_cmd_lock_open(const struct rtpa_motor_context *ctx,
                              enum rtpa_cmd_slot slot)
{
    struct stat st;
    char path[96];
    int ret;
    int fd;

    ret = rtpa_cmd_lock_path(ctx, slot, path, sizeof(path));
    if (ret != 0)
    {
        return ret;
    }

    fd = open(path, O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0)
    {
        return -errno;
    }
    if (fstat(fd, &st) != 0)
    {
        int ret = -errno;
        close(fd);
        return ret;
    }
    if (!S_ISREG(st.st_mode) || (st.st_uid != geteuid()))
    {
        close(fd);
        return -EPERM;
    }
    return fd;
}

static int rtpa_cmd_lock_set(int fd, short type)
{
    struct flock fl;

    memset(&fl, 0, sizeof(fl));
    fl.l_type = type;
    fl.l_whence = SEEK_SET;
    return fcntl(fd, F_OFD_SETLK, &fl);
}

static int rtpa_cmd_lock_acquire(int fd, uint64_t deadline_ms)
{
    for (;;)
    {
        if (rtpa_cmd_lock_set(fd, F_WRLCK) == 0)
        {
            return 0;
        }
        if ((errno != EACCES) && (errno != EAGAIN) && (errno != EINTR))
        {
            return -errno;
        }
        if (monotonic_ms() >= deadline_ms)
        {
            return -EBUSY;
        }
        usleep(RTPA_CMD_LOCK_RETRY_US);
    }
}

static void rtpa_cmd_lock_close(struct rtpa_cmd_lock *lock)
{
    if ((lock == NULL) || (lock->fd < 0))
    {
        return;
    }
    (void)rtpa_cmd_lock_set(lock->fd, F_UNLCK);
    close(lock->fd);
    lock->fd = -1;
}

static int rtpa_cmd_state_read(int fd, struct rtpa_cmd_lock_state *state)
{
    uint8_t *out = (uint8_t *)state;
    size_t done = 0U;

    while (done < sizeof(*state))
    {
        ssize_t len = pread(fd, out + done, sizeof(*state) - done, (off_t)done);

        if (len > 0)
        {
            done += (size_t)len;
            continue;
        }
        if ((len < 0) && (errno == EINTR))
        {
            continue;
        }
        if (len < 0)
        {
            return -errno;
        }
        break;
    }

    if (done == 0U)
    {
        memset(state, 0, sizeof(*state));
        state->magic = RTPA_CMD_LOCK_MAGIC;
        state->version = RTPA_CMD_LOCK_VERSION;
        state->size = sizeof(*state);
        return 0;
    }
    if (done != sizeof(*state))
    {
        return -EPROTO;
    }
    if ((state->magic != RTPA_CMD_LOCK_MAGIC) ||
        (state->version != RTPA_CMD_LOCK_VERSION) ||
        (state->size != sizeof(*state)))
    {
        return -EPROTONOSUPPORT;
    }
    return 0;
}

static int rtpa_cmd_state_write(int fd, const struct rtpa_cmd_lock_state *state)
{
    const uint8_t *in = (const uint8_t *)state;
    size_t done = 0U;

    while (done < sizeof(*state))
    {
        ssize_t len = pwrite(fd, in + done, sizeof(*state) - done, (off_t)done);

        if (len > 0)
        {
            done += (size_t)len;
            continue;
        }
        if ((len < 0) && (errno == EINTR))
        {
            continue;
        }
        return (len == 0) ? -EIO : -errno;
    }
    return 0;
}

static void rtpa_cmd_slot_values(struct rtpa_motor_context *ctx,
                                 enum rtpa_cmd_slot slot,
                                 uint32_t *seq,
                                 uint32_t *ack)
{
    switch (slot)
    {
        case RTPA_CMD_SLOT_STEPPER:
            *seq = ctx->stepper->cmd.seq;
            *ack = ctx->stepper->cmd.ack;
            break;
        case RTPA_CMD_SLOT_GIMBAL:
            *seq = ctx->gimbal->cmd.seq;
            *ack = ctx->gimbal->cmd.ack;
            break;
        case RTPA_CMD_SLOT_LINKAGE:
            *seq = ctx->linkage->cmd.seq;
            *ack = ctx->linkage->cmd.ack;
            break;
        case RTPA_CMD_SLOT_COUNT:
            *seq = 0U;
            *ack = 0U;
            break;
    }
}

static int rtpa_cmd_slot_lock(struct rtpa_motor_context *ctx,
                              enum rtpa_cmd_slot slot,
                              uint32_t timeout_ms,
                              struct rtpa_cmd_lock *lock)
{
    struct rtpa_cmd_owner *owner;
    uint32_t seq;
    uint32_t ack;
    int ret;

    memset(lock, 0, sizeof(*lock));
    lock->fd = rtpa_cmd_lock_open(ctx, slot);
    if (lock->fd < 0)
    {
        return lock->fd;
    }
    lock->slot = slot;
    lock->deadline_ms = monotonic_ms() + timeout_ms;
    ret = rtpa_proc_identity(getpid(), &lock->owner_start_time, NULL);
    if ((ret != 0) || (lock->owner_start_time == 0U))
    {
        rtpa_cmd_lock_close(lock);
        return (ret != 0) ? ret : -EPROTO;
    }

    for (;;)
    {
        ret = rtpa_cmd_lock_acquire(lock->fd, lock->deadline_ms);
        if (ret != 0)
        {
            close(lock->fd);
            lock->fd = -1;
            return ret;
        }
        ret = rtpa_cmd_state_read(lock->fd, &lock->state);
        if (ret != 0)
        {
            rtpa_cmd_lock_close(lock);
            return ret;
        }

        rtpa_barrier();
        rtpa_cmd_slot_values(ctx, slot, &seq, &ack);
        owner = &lock->state.owners[slot];
        if (owner->pid != 0)
        {
            if ((seq == ack) && (owner->seq != seq))
            {
                memset(owner, 0, sizeof(*owner));
                ret = rtpa_cmd_state_write(lock->fd, &lock->state);
                if (ret != 0)
                {
                    rtpa_cmd_lock_close(lock);
                    return ret;
                }
            }
            else if (rtpa_cmd_owner_alive(owner) || (seq != ack))
            {
                (void)rtpa_cmd_lock_set(lock->fd, F_UNLCK);
                if (monotonic_ms() >= lock->deadline_ms)
                {
                    close(lock->fd);
                    lock->fd = -1;
                    return -EBUSY;
                }
                usleep(RTPA_CMD_LOCK_RETRY_US);
                continue;
            }
            else
            {
                memset(owner, 0, sizeof(*owner));
                ret = rtpa_cmd_state_write(lock->fd, &lock->state);
                if (ret != 0)
                {
                    rtpa_cmd_lock_close(lock);
                    return ret;
                }
            }
        }

        if (seq == ack)
        {
            return 0;
        }

        (void)rtpa_cmd_lock_set(lock->fd, F_UNLCK);
        if (monotonic_ms() >= lock->deadline_ms)
        {
            close(lock->fd);
            lock->fd = -1;
            return -EBUSY;
        }
        usleep(RTPA_CMD_LOCK_RETRY_US);
    }
}

static int rtpa_cmd_slot_publish(struct rtpa_cmd_lock *lock, uint32_t seq)
{
    struct rtpa_cmd_owner *owner = &lock->state.owners[lock->slot];
    int ret;

    owner->pid = (int32_t)getpid();
    owner->seq = seq;
    owner->start_time = lock->owner_start_time;
    ret = rtpa_cmd_state_write(lock->fd, &lock->state);
    if (ret != 0)
    {
        rtpa_cmd_lock_close(lock);
    }
    return ret;
}

static int rtpa_cmd_slot_relock(struct rtpa_motor_context *ctx,
                                struct rtpa_cmd_lock *lock,
                                uint32_t seq)
{
    struct rtpa_cmd_owner *owner;
    uint64_t deadline_ms = monotonic_ms() + RTPA_CMD_LOCK_CLEANUP_MS;
    int ret;

    lock->fd = rtpa_cmd_lock_open(ctx, lock->slot);
    if (lock->fd < 0)
    {
        return lock->fd;
    }
    ret = rtpa_cmd_lock_acquire(lock->fd, deadline_ms);
    if (ret != 0)
    {
        close(lock->fd);
        lock->fd = -1;
        return ret;
    }
    ret = rtpa_cmd_state_read(lock->fd, &lock->state);
    if (ret != 0)
    {
        rtpa_cmd_lock_close(lock);
        return ret;
    }
    owner = &lock->state.owners[lock->slot];
    if (!rtpa_cmd_owner_matches(owner, lock->owner_start_time) || (owner->seq != seq))
    {
        rtpa_cmd_lock_close(lock);
        return -EPROTO;
    }
    return 0;
}

static int rtpa_cmd_slot_clear_owner(struct rtpa_cmd_lock *lock)
{
    struct rtpa_cmd_owner *owner = &lock->state.owners[lock->slot];
    int ret;

    memset(owner, 0, sizeof(*owner));
    ret = rtpa_cmd_state_write(lock->fd, &lock->state);
    rtpa_cmd_lock_close(lock);
    return ret;
}

static void rtpa_cmd_slot_abandon(struct rtpa_motor_context *ctx,
                                  struct rtpa_cmd_lock *lock,
                                  uint32_t seq)
{
    if (rtpa_cmd_slot_relock(ctx, lock, seq) == 0)
    {
        (void)rtpa_cmd_slot_clear_owner(lock);
    }
}

static int rtpa_cmd_slot_finish(struct rtpa_motor_context *ctx,
                                struct rtpa_cmd_lock *lock,
                                uint32_t seq,
                                struct rtpa_cmd_response *response)
{
    uint32_t current_seq;
    uint32_t ack;
    int ret;

    rtpa_barrier();
    rtpa_cmd_slot_values(ctx, lock->slot, &current_seq, &ack);
    if ((current_seq != seq) || (ack != seq))
    {
        return -EPROTO;
    }

    memset(response, 0, sizeof(*response));
    switch (lock->slot)
    {
        case RTPA_CMD_SLOT_STEPPER:
            response->result = ctx->stepper->cmd.result;
            break;
        case RTPA_CMD_SLOT_GIMBAL:
            response->result = ctx->gimbal->cmd.result;
            response->param_len = ctx->gimbal->cmd.param_len;
            response->param_value = ctx->gimbal->cmd.param_value;
            break;
        case RTPA_CMD_SLOT_LINKAGE:
            response->result = ctx->linkage->cmd.result;
            break;
        case RTPA_CMD_SLOT_COUNT:
            return -EINVAL;
    }

    ret = rtpa_cmd_slot_relock(ctx, lock, seq);
    if (ret != 0)
    {
        fprintf(stderr,
                "rtpa command slot %d owner relock failed after ACK: %d\n",
                lock->slot, ret);
        return 0;
    }
    ret = rtpa_cmd_slot_clear_owner(lock);
    if (ret != 0)
    {
        fprintf(stderr,
                "rtpa command slot %d owner cleanup failed after ACK: %d\n",
                lock->slot, ret);
    }
    return 0;
}

static uint32_t rtpa_cmd_timeout_remaining(const struct rtpa_cmd_lock *lock)
{
    uint64_t now = monotonic_ms();
    uint64_t remaining;

    if (now >= lock->deadline_ms)
    {
        return 0U;
    }
    remaining = lock->deadline_ms - now;
    return (remaining > UINT32_MAX) ? UINT32_MAX : (uint32_t)remaining;
}

static uint32_t next_seq(volatile struct rtpa_stepper_block *block)
{
    uint32_t seq = block->cmd.seq + 1U;

    if (seq == 0U)
    {
        seq = 1U;
    }

    return seq;
}

static uint32_t next_gimbal_seq(volatile struct rtpa_gimbal_block *block)
{
    uint32_t seq = block->cmd.seq + 1U;

    if (seq == 0U)
    {
        seq = 1U;
    }

    return seq;
}

static uint32_t next_msh_seq(volatile struct rtpa_msh_block *block)
{
    uint32_t seq = block->seq + 1U;

    if (seq == 0U)
    {
        seq = 1U;
    }

    return seq;
}

static uint32_t next_linkage_seq(volatile struct rtpa_linkage_block *block)
{
    uint32_t seq = block->cmd.seq + 1U;

    if (seq == 0U)
    {
        seq = 1U;
    }

    return seq;
}

static int32_t apply_calibration(int32_t value, uint32_t scale_ppm)
{
    int64_t scaled;

    if (scale_ppm == 0U)
    {
        scale_ppm = RTPA_MOTOR_SCALE_PPM_DEFAULT;
    }

    scaled = (int64_t)value * (int64_t)scale_ppm;
    if (scaled >= 0)
    {
        scaled += (int64_t)RTPA_MOTOR_SCALE_PPM_DEFAULT / 2;
    }
    else
    {
        scaled -= (int64_t)RTPA_MOTOR_SCALE_PPM_DEFAULT / 2;
    }
    scaled /= (int64_t)RTPA_MOTOR_SCALE_PPM_DEFAULT;

    if (scaled > INT32_MAX)
    {
        return INT32_MAX;
    }
    if (scaled < INT32_MIN)
    {
        return INT32_MIN;
    }

    return (int32_t)scaled;
}

static int wait_ack(volatile struct rtpa_stepper_block *block, uint32_t seq, uint32_t timeout_ms)
{
    uint64_t start = monotonic_ms();

    while ((monotonic_ms() - start) < timeout_ms)
    {
        rtpa_barrier();
        if (block->cmd.ack == seq)
        {
            return 0;
        }
        usleep(RTPA_MOTOR_POLL_US);
    }

    return -ETIMEDOUT;
}

static int wait_gimbal_ack(volatile struct rtpa_gimbal_block *block, uint32_t seq, uint32_t timeout_ms)
{
    uint64_t start = monotonic_ms();

    while ((monotonic_ms() - start) < timeout_ms)
    {
        rtpa_barrier();
        if (block->cmd.ack == seq)
        {
            return 0;
        }
        usleep(RTPA_MOTOR_POLL_US);
    }

    return -ETIMEDOUT;
}

static int wait_msh_ack(volatile struct rtpa_msh_block *block, uint32_t seq, uint32_t timeout_ms)
{
    uint64_t start = monotonic_ms();

    while ((monotonic_ms() - start) < timeout_ms)
    {
        rtpa_barrier();
        if (block->ack == seq)
        {
            return 0;
        }
        usleep(RTPA_MOTOR_POLL_US);
    }

    return -ETIMEDOUT;
}

static int wait_linkage_ack(volatile struct rtpa_linkage_block *block, uint32_t seq, uint32_t timeout_ms)
{
    uint64_t start = monotonic_ms();

    while ((monotonic_ms() - start) < timeout_ms)
    {
        rtpa_barrier();
        if (block->cmd.ack == seq)
        {
            return 0;
        }
        usleep(RTPA_MOTOR_POLL_US);
    }

    return -ETIMEDOUT;
}

static int rtpa_msh_lock(int *lock_fd, uint32_t timeout_ms)
{
    struct flock fl;
    uint64_t start;
    int fd;

    if (lock_fd == NULL)
    {
        return -EINVAL;
    }

    fd = open(RTPA_MSH_LOCK_PATH, O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (fd < 0)
    {
        return -errno;
    }

    memset(&fl, 0, sizeof(fl));
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;

    start = monotonic_ms();
    while (fcntl(fd, F_SETLK, &fl) != 0)
    {
        if ((errno != EACCES) && (errno != EAGAIN))
        {
            int ret = -errno;
            close(fd);
            return ret;
        }
        if ((monotonic_ms() - start) >= timeout_ms)
        {
            close(fd);
            return -EBUSY;
        }
        usleep(RTPA_MOTOR_POLL_US);
    }

    *lock_fd = fd;
    return 0;
}

static void rtpa_msh_unlock(int lock_fd)
{
    struct flock fl;

    if (lock_fd < 0)
    {
        return;
    }

    memset(&fl, 0, sizeof(fl));
    fl.l_type = F_UNLCK;
    fl.l_whence = SEEK_SET;
    (void)fcntl(lock_fd, F_SETLK, &fl);
    close(lock_fd);
}

static int check_magic(struct rtpa_motor_context *ctx)
{
    if (ctx->header->magic != RTPA_SHM_MAGIC)
    {
        return -EINVAL;
    }
    if (ctx->stepper->magic != RTPA_STEPPER_MAGIC)
    {
        return -EINVAL;
    }
    if ((ctx->header->version != RTPA_ABI_VERSION) ||
        (ctx->stepper->version != RTPA_STEPPER_VERSION))
    {
        return -EPROTONOSUPPORT;
    }

    return 0;
}

static int check_gimbal_magic(struct rtpa_motor_context *ctx)
{
    if ((ctx == NULL) || (ctx->gimbal == NULL) || (ctx->gimbal->magic != RTPA_GIMBAL_MAGIC))
    {
        return -ENODEV;
    }
    if ((ctx->gimbal->version != RTPA_GIMBAL_VERSION) ||
        (ctx->gimbal->size != RTPA_GIMBAL_SIZE))
    {
        return -EPROTONOSUPPORT;
    }
    return 0;
}

static int check_linkage_magic(struct rtpa_motor_context *ctx)
{
    if ((ctx == NULL) || (ctx->linkage == NULL) || (ctx->linkage->magic != RTPA_LINKAGE_MAGIC))
    {
        return -ENODEV;
    }
    if ((ctx->linkage->version != RTPA_LINKAGE_VERSION) ||
        (ctx->linkage->size != RTPA_LINKAGE_SIZE))
    {
        return -EPROTONOSUPPORT;
    }
    return 0;
}

static int32_t rtpa_linkage_ring_mdeg(int32_t angle_mdeg)
{
    int32_t normalized = angle_mdeg % 360000;

    if (normalized < 0)
    {
        normalized += 360000;
    }
    return normalized;
}

static int rtpa_linkage_status_invariants(const struct rtpa_linkage_status *status)
{
    static const int32_t scan4_angles_mdeg[4] = {0, 90000, 180000, 270000};

    if ((status->magic != RTPA_LINKAGE_MAGIC) ||
        (status->version != RTPA_LINKAGE_VERSION) ||
        (status->size != RTPA_LINKAGE_STATUS_SIZE) ||
        ((status->update_seq & 1U) != 0U))
    {
        return -EPROTO;
    }
    if ((status->task_type > RTPA_LINKAGE_TASK_SCAN4) ||
        (status->task_state > RTPA_LINKAGE_STATE_ABORTED) ||
        (status->capture_index > 4U) ||
        (status->capture_ready_seq > 4U) ||
        (status->capture_done_seq > status->capture_ready_seq))
    {
        return -EPROTO;
    }
    if ((status->task_type == RTPA_LINKAGE_TASK_SCAN4) &&
        (status->capture_index < 4U) &&
        (rtpa_linkage_ring_mdeg(status->target_turntable_mdeg) !=
         scan4_angles_mdeg[status->capture_index]))
    {
        return -EPROTO;
    }
    if ((status->flags & RTPA_LINKAGE_FLAG_CAPTURE_READY) != 0U)
    {
        if ((status->task_type != RTPA_LINKAGE_TASK_SCAN4) ||
            (status->task_state != RTPA_LINKAGE_STATE_WAIT_CAPTURE_DONE) ||
            (status->capture_index >= 4U) ||
            (status->capture_ready_seq != status->capture_index + 1U) ||
            (status->capture_done_seq >= status->capture_ready_seq))
        {
            return -EPROTO;
        }
    }
    if (status->task_state == RTPA_LINKAGE_STATE_DONE)
    {
        if ((status->task_type != RTPA_LINKAGE_TASK_NONE) ||
            (status->capture_index != 4U) ||
            (status->capture_ready_seq != 4U) ||
            (status->capture_done_seq != 4U))
        {
            return -EPROTO;
        }
    }
    if ((status->task_type == RTPA_LINKAGE_TASK_NONE) &&
        (status->task_state != RTPA_LINKAGE_STATE_IDLE) &&
        (status->task_state != RTPA_LINKAGE_STATE_DONE) &&
        (status->task_state != RTPA_LINKAGE_STATE_FAULT) &&
        (status->task_state != RTPA_LINKAGE_STATE_ABORTED))
    {
        return -EPROTO;
    }

    return 0;
}

static int send_cmd(struct rtpa_motor_context *ctx, const struct rtpa_stepper_cmd *src)
{
    volatile struct rtpa_stepper_block *block = ctx->stepper;
    struct rtpa_cmd_lock lock;
    struct rtpa_cmd_response response;
    uint32_t seq;
    uint32_t timeout_ms = ctx->timeout_ms;
    uint32_t ack_timeout_ms;
    int ret;

    if (src->timeout_ms != 0U)
    {
        timeout_ms = src->timeout_ms;
    }

    ret = rtpa_cmd_slot_lock(ctx, RTPA_CMD_SLOT_STEPPER, timeout_ms, &lock);
    if (ret != 0)
    {
        return ret;
    }
    seq = next_seq(block);
    ret = rtpa_cmd_slot_publish(&lock, seq);
    if (ret != 0)
    {
        return ret;
    }

    block->cmd.magic = RTPA_STEPPER_MAGIC;
    block->cmd.version = RTPA_STEPPER_VERSION;
    block->cmd.size = RTPA_STEPPER_CMD_SIZE;
    block->cmd.cmd = src->cmd;
    block->cmd.motor = src->motor;
    block->cmd.flags = src->flags;
    block->cmd.degrees_mdeg = src->degrees_mdeg;
    block->cmd.pulse_per_degree = src->pulse_per_degree;
    block->cmd.frequency_hz = src->frequency_hz;
    block->cmd.target_pulses = src->target_pulses;
    block->cmd.position_counts = src->position_counts;
    block->cmd.linear_um = src->linear_um;
    block->cmd.speed_rpm = src->speed_rpm;
    block->cmd.accel = src->accel;
    block->cmd.can_bitrate = (src->can_bitrate != 0U) ? src->can_bitrate : ctx->can_bitrate;
    block->cmd.home_current_ma = src->home_current_ma;
    block->cmd.home_offset_counts = src->home_offset_counts;
    block->cmd.timeout_ms = src->timeout_ms;
    block->cmd.result = UINT32_MAX;
    rtpa_barrier();
    block->cmd.seq = seq;
    rtpa_barrier();
    rtpa_cmd_lock_close(&lock);

    ack_timeout_ms = rtpa_cmd_timeout_remaining(&lock);
    if ((ack_timeout_ms == 0U) || (wait_ack(block, seq, ack_timeout_ms) != 0))
    {
        rtpa_cmd_slot_abandon(ctx, &lock, seq);
        return -ETIMEDOUT;
    }

    ret = rtpa_cmd_slot_finish(ctx, &lock, seq, &response);
    if (ret != 0)
    {
        return ret;
    }
    return (response.result == RTPA_STEPPER_RESULT_OK) ? 0 : (int)response.result;
}

static int send_gimbal_cmd(struct rtpa_motor_context *ctx, struct rtpa_gimbal_cmd *src)
{
    volatile struct rtpa_gimbal_block *block = ctx->gimbal;
    struct rtpa_cmd_lock lock;
    struct rtpa_cmd_response response;
    uint32_t seq;
    uint32_t timeout_ms = ctx->timeout_ms;
    uint32_t ack_timeout_ms;
    int ret;

    ret = check_gimbal_magic(ctx);
    if (ret != 0)
    {
        return ret;
    }

    if ((src != NULL) && (src->timeout_ms != 0U))
    {
        timeout_ms = src->timeout_ms;
    }

    ret = rtpa_cmd_slot_lock(ctx, RTPA_CMD_SLOT_GIMBAL, timeout_ms, &lock);
    if (ret != 0)
    {
        return ret;
    }
    seq = next_gimbal_seq(block);
    ret = rtpa_cmd_slot_publish(&lock, seq);
    if (ret != 0)
    {
        return ret;
    }

    block->cmd.magic = RTPA_GIMBAL_MAGIC;
    block->cmd.version = RTPA_GIMBAL_VERSION;
    block->cmd.size = RTPA_GIMBAL_CMD_SIZE;
    block->cmd.cmd = src->cmd;
    block->cmd.axis = src->axis;
    block->cmd.flags = src->flags;
    block->cmd.target_mdeg = src->target_mdeg;
    block->cmd.interval_ms = src->interval_ms;
    block->cmd.velocity_dps = src->velocity_dps;
    block->cmd.power_mw = src->power_mw;
    block->cmd.param_id = src->param_id;
    block->cmd.param_len = src->param_len;
    block->cmd.param_value = src->param_value;
    block->cmd.baudrate = src->baudrate;
    block->cmd.timeout_ms = src->timeout_ms;
    block->cmd.result = UINT32_MAX;
    rtpa_barrier();
    block->cmd.seq = seq;
    rtpa_barrier();
    rtpa_cmd_lock_close(&lock);

    ack_timeout_ms = rtpa_cmd_timeout_remaining(&lock);
    if ((ack_timeout_ms == 0U) || (wait_gimbal_ack(block, seq, ack_timeout_ms) != 0))
    {
        rtpa_cmd_slot_abandon(ctx, &lock, seq);
        return -ETIMEDOUT;
    }

    ret = rtpa_cmd_slot_finish(ctx, &lock, seq, &response);
    if (ret != 0)
    {
        return ret;
    }
    if (src->cmd == RTPA_GIMBAL_CMD_READ_PARAM)
    {
        src->param_len = response.param_len;
        src->param_value = response.param_value;
    }

    return (response.result == RTPA_GIMBAL_RESULT_OK) ? 0 : (int)response.result;
}

static int wait_stepper_motion_complete(struct rtpa_motor_context *ctx,
                                        uint32_t motor,
                                        uint32_t timeout_ms)
{
    struct rtpa_stepper_motor_status status;
    uint64_t start;
    int64_t error;
    int result;

    if ((ctx == NULL) || (motor >= RTPA_STEPPER_MOTOR_COUNT))
    {
        return -EINVAL;
    }
    if (timeout_ms == 0U)
    {
        timeout_ms = RTPA_MOTOR_DEFAULT_MOTION_TIMEOUT_MS;
    }

    start = monotonic_ms();
    while ((monotonic_ms() - start) < timeout_ms)
    {
        rtpa_barrier();
        rtpa_volatile_memcpy_from(&status, &ctx->stepper->motors[motor], sizeof(status));
        if (status.is_moving == 0U)
        {
            error = status.target_position_counts - status.actual_position_counts;
            if ((status.last_result == RTPA_STEPPER_RESULT_OK) &&
                (status.in_position != 0U))
            {
                return 0;
            }
            result = (status.last_result == RTPA_STEPPER_RESULT_OK) ?
                     -ERANGE : (int)status.last_result;
            fprintf(stderr,
                    "rtpa stepper move failed: motor=%u result=%d target=%" PRId64
                    " actual=%" PRId64 " error=%" PRId64 "\n",
                    motor, result, status.target_position_counts,
                    status.actual_position_counts, error);
            return result;
        }
        usleep(RTPA_MOTOR_POLL_US);
    }

    rtpa_barrier();
    rtpa_volatile_memcpy_from(&status, &ctx->stepper->motors[motor], sizeof(status));
    error = status.target_position_counts - status.actual_position_counts;
    fprintf(stderr,
            "rtpa stepper move timeout: motor=%u result=%d target=%" PRId64
            " actual=%" PRId64 " error=%" PRId64 "\n",
            motor, -ETIMEDOUT, status.target_position_counts,
            status.actual_position_counts, error);
    return -ETIMEDOUT;
}

static int wait_gimbal_motion_complete(struct rtpa_motor_context *ctx,
                                       uint32_t axis,
                                       uint32_t timeout_ms)
{
    struct rtpa_gimbal_axis_status status;
    uint64_t start;
    int64_t error;
    int result;

    if ((ctx == NULL) || (axis >= RTPA_GIMBAL_AXIS_COUNT))
    {
        return -EINVAL;
    }
    if (timeout_ms == 0U)
    {
        timeout_ms = RTPA_MOTOR_DEFAULT_MOTION_TIMEOUT_MS;
    }

    start = monotonic_ms();
    while ((monotonic_ms() - start) < timeout_ms)
    {
        rtpa_barrier();
        rtpa_volatile_memcpy_from(&status, &ctx->gimbal->axes[axis], sizeof(status));
        if (status.moving == 0U)
        {
            error = (int64_t)status.target_mdeg - (int64_t)status.actual_mdeg;
            if (error < 0)
            {
                error = -error;
            }
            if ((status.last_result == RTPA_GIMBAL_RESULT_OK) && (error <= 500LL))
            {
                return 0;
            }
            result = (status.last_result == RTPA_GIMBAL_RESULT_OK) ?
                     -ERANGE : (int)status.last_result;
            fprintf(stderr,
                    "rtpa gimbal move failed: axis=%u result=%d target=%d actual=%d error=%" PRId64 "\n",
                    axis, result, status.target_mdeg, status.actual_mdeg, error);
            return result;
        }
        usleep(RTPA_MOTOR_POLL_US);
    }

    rtpa_barrier();
    rtpa_volatile_memcpy_from(&status, &ctx->gimbal->axes[axis], sizeof(status));
    error = (int64_t)status.target_mdeg - (int64_t)status.actual_mdeg;
    fprintf(stderr,
            "rtpa gimbal move timeout: axis=%u result=%d target=%d actual=%d error=%" PRId64 "\n",
            axis, -ETIMEDOUT, status.target_mdeg, status.actual_mdeg, error);
    return -ETIMEDOUT;
}

static int send_linkage_cmd(struct rtpa_motor_context *ctx, const struct rtpa_linkage_cmd *src)
{
    volatile struct rtpa_linkage_block *block;
    struct rtpa_cmd_lock lock;
    struct rtpa_cmd_response response;
    uint32_t seq;
    uint32_t timeout_ms;
    uint32_t ack_timeout_ms;
    int ret;

    ret = check_linkage_magic(ctx);
    if (ret != 0)
    {
        return ret;
    }

    block = ctx->linkage;
    timeout_ms = ctx->timeout_ms;
    if ((src != NULL) && (src->timeout_ms != 0U))
    {
        timeout_ms = src->timeout_ms;
    }

    ret = rtpa_cmd_slot_lock(ctx, RTPA_CMD_SLOT_LINKAGE, timeout_ms, &lock);
    if (ret != 0)
    {
        return ret;
    }
    seq = next_linkage_seq(block);
    ret = rtpa_cmd_slot_publish(&lock, seq);
    if (ret != 0)
    {
        return ret;
    }

    block->cmd.magic = RTPA_LINKAGE_MAGIC;
    block->cmd.version = RTPA_LINKAGE_VERSION;
    block->cmd.size = RTPA_LINKAGE_CMD_SIZE;
    block->cmd.cmd = src->cmd;
    block->cmd.task_type = src->task_type;
    block->cmd.flags = src->flags;
    block->cmd.capture_done_seq = src->capture_done_seq;
    block->cmd.timeout_ms = src->timeout_ms;
    block->cmd.target_turntable_mdeg = src->target_turntable_mdeg;
    block->cmd.target_height_um = src->target_height_um;
    block->cmd.target_pan_mdeg = src->target_pan_mdeg;
    block->cmd.target_tilt_mdeg = src->target_tilt_mdeg;
    block->cmd.result = UINT32_MAX;
    rtpa_barrier();
    block->cmd.seq = seq;
    rtpa_barrier();
    rtpa_cmd_lock_close(&lock);

    ack_timeout_ms = rtpa_cmd_timeout_remaining(&lock);
    if ((ack_timeout_ms == 0U) || (wait_linkage_ack(block, seq, ack_timeout_ms) != 0))
    {
        rtpa_cmd_slot_abandon(ctx, &lock, seq);
        return -ETIMEDOUT;
    }

    ret = rtpa_cmd_slot_finish(ctx, &lock, seq, &response);
    if (ret != 0)
    {
        return ret;
    }
    return (response.result == RTPA_LINKAGE_RESULT_OK) ? 0 : (int)response.result;
}

int rtpa_motor_open(struct rtpa_motor_context **out, const struct rtpa_motor_options *options)
{
    struct rtpa_motor_context *ctx;
    int ret;

    if (out == NULL)
    {
        return -EINVAL;
    }

    ctx = calloc(1, sizeof(*ctx));
    if (ctx == NULL)
    {
        return -ENOMEM;
    }

    ctx->fd = -1;
    ctx->shm_base = (options != NULL && options->shm_base != 0U) ?
                    options->shm_base : RTPA_SHM_DEFAULT_BASE;
    ctx->shm_size = (options != NULL && options->shm_size != 0U) ?
                    options->shm_size : RTPA_SHM_DEFAULT_SIZE;
    ctx->timeout_ms = (options != NULL && options->timeout_ms != 0U) ?
                      options->timeout_ms : RTPA_MOTOR_DEFAULT_TIMEOUT_MS;
    ctx->can_bitrate = 500000U;
    ctx->calibration.turntable_scale_ppm = RTPA_MOTOR_SCALE_PPM_DEFAULT;
    ctx->calibration.linear_scale_ppm = RTPA_MOTOR_SCALE_PPM_DEFAULT;

    ctx->fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (ctx->fd < 0)
    {
        ret = -errno;
        free(ctx);
        return ret;
    }

    ctx->base = mmap(NULL,
                     ctx->shm_size,
                     PROT_READ | PROT_WRITE,
                     MAP_SHARED,
                     ctx->fd,
                     ctx->shm_base);
    if (ctx->base == MAP_FAILED)
    {
        ret = -errno;
        close(ctx->fd);
        free(ctx);
        return ret;
    }

    ctx->header = (volatile struct rtpa_shm_header *)ctx->base;
    ctx->stepper = (volatile struct rtpa_stepper_block *)(ctx->base + RTPA_STEPPER_OFFSET);
    ctx->gimbal = (volatile struct rtpa_gimbal_block *)(ctx->base + RTPA_GIMBAL_OFFSET);
    ctx->msh = (volatile struct rtpa_msh_block *)(ctx->base + RTPA_MSH_OFFSET);
    ctx->linkage = (volatile struct rtpa_linkage_block *)(ctx->base + RTPA_LINKAGE_OFFSET);
    ret = check_magic(ctx);
    if (ret != 0)
    {
        rtpa_motor_close(ctx);
        return ret;
    }

    *out = ctx;
    return 0;
}

void rtpa_motor_close(struct rtpa_motor_context *ctx)
{
    if (ctx == NULL)
    {
        return;
    }

    if ((ctx->base != NULL) && (ctx->base != MAP_FAILED))
    {
        munmap((void *)ctx->base, ctx->shm_size);
    }
    if (ctx->fd >= 0)
    {
        close(ctx->fd);
    }
    free(ctx);
}

int rtpa_motor_get_status(struct rtpa_motor_context *ctx, struct rtpa_motor_status_snapshot *status)
{
    uint32_t i;

    if ((ctx == NULL) || (status == NULL))
    {
        return -EINVAL;
    }

    rtpa_barrier();
    status->heartbeat = ctx->stepper->heartbeat;
    status->last_seq = ctx->stepper->last_seq;
    status->last_ack = ctx->stepper->last_ack;
    status->last_result = ctx->stepper->last_result;
    status->last_error = ctx->stepper->last_error;
    for (i = 0; i < RTPA_STEPPER_MOTOR_COUNT; i++)
    {
        memcpy(&status->motors[i],
               (const void *)&ctx->stepper->motors[i],
               sizeof(status->motors[i]));
    }

    return 0;
}

int rtpa_motor_get_system_stats(struct rtpa_motor_context *ctx, struct rtpa_system_stats *stats)
{
    if ((ctx == NULL) || (stats == NULL))
    {
        return -EINVAL;
    }

    rtpa_barrier();
    memcpy(stats,
           (const void *)(ctx->base + RTPA_SYSTEM_STATS_OFFSET),
           sizeof(*stats));
    return 0;
}

int rtpa_motor_set_can_bitrate(struct rtpa_motor_context *ctx, uint32_t bitrate)
{
    if (ctx == NULL)
    {
        return -EINVAL;
    }
    if ((bitrate != 500000U) && (bitrate != 1000000U))
    {
        return -EINVAL;
    }

    ctx->can_bitrate = bitrate;
    return 0;
}

int rtpa_motor_set_calibration(struct rtpa_motor_context *ctx,
                               const struct rtpa_motor_calibration *calibration)
{
    if ((ctx == NULL) || (calibration == NULL))
    {
        return -EINVAL;
    }
    if ((calibration->turntable_scale_ppm < RTPA_MOTOR_SCALE_PPM_MIN) ||
        (calibration->turntable_scale_ppm > RTPA_MOTOR_SCALE_PPM_MAX) ||
        (calibration->linear_scale_ppm < RTPA_MOTOR_SCALE_PPM_MIN) ||
        (calibration->linear_scale_ppm > RTPA_MOTOR_SCALE_PPM_MAX))
    {
        return -EINVAL;
    }

    ctx->calibration = *calibration;
    return 0;
}

static int parse_json_u32_after_key(const char *json, const char *key, uint32_t *out)
{
    const char *pos;
    const char *colon;
    char *end = NULL;
    unsigned long value;

    if ((json == NULL) || (key == NULL) || (out == NULL))
    {
        return -EINVAL;
    }

    pos = strstr(json, key);
    if (pos == NULL)
    {
        return -ENOENT;
    }
    colon = strchr(pos, ':');
    if (colon == NULL)
    {
        return -EINVAL;
    }

    errno = 0;
    value = strtoul(colon + 1, &end, 10);
    if ((errno != 0) || (end == colon + 1) || (value > UINT32_MAX))
    {
        return -EINVAL;
    }

    *out = (uint32_t)value;
    return 0;
}

static int scale_factor_to_ppm(const char *json, const char *axis_name, uint32_t *out)
{
    const char *axis;
    const char *scale;
    const char *colon;
    char *end = NULL;
    double factor;

    if ((json == NULL) || (axis_name == NULL) || (out == NULL))
    {
        return -EINVAL;
    }

    axis = strstr(json, axis_name);
    if (axis == NULL)
    {
        return -ENOENT;
    }
    scale = strstr(axis, "\"scale_factor\"");
    if (scale == NULL)
    {
        return -ENOENT;
    }
    colon = strchr(scale, ':');
    if (colon == NULL)
    {
        return -EINVAL;
    }

    errno = 0;
    factor = strtod(colon + 1, &end);
    if ((errno != 0) || (end == colon + 1) || (factor <= 0.0))
    {
        return -EINVAL;
    }

    factor = (factor * 1000000.0) + 0.5;
    if ((factor < (double)RTPA_MOTOR_SCALE_PPM_MIN) ||
        (factor > (double)RTPA_MOTOR_SCALE_PPM_MAX))
    {
        return -EINVAL;
    }

    *out = (uint32_t)factor;
    return 0;
}

int rtpa_motor_load_calibration_json(struct rtpa_motor_context *ctx, const char *path)
{
    struct rtpa_motor_calibration calibration;
    FILE *file;
    char *json;
    long length;
    size_t read_len;
    int ret;

    if ((ctx == NULL) || (path == NULL) || (path[0] == '\0'))
    {
        return -EINVAL;
    }

    file = fopen(path, "rb");
    if (file == NULL)
    {
        return -errno;
    }
    if ((fseek(file, 0L, SEEK_END) != 0) || ((length = ftell(file)) < 0) ||
        (length > (long)RTPA_MOTOR_CAL_JSON_MAX) || (fseek(file, 0L, SEEK_SET) != 0))
    {
        ret = -EINVAL;
        fclose(file);
        return ret;
    }

    json = calloc((size_t)length + 1U, 1U);
    if (json == NULL)
    {
        fclose(file);
        return -ENOMEM;
    }

    read_len = fread(json, 1U, (size_t)length, file);
    if ((read_len != (size_t)length) || ferror(file))
    {
        free(json);
        fclose(file);
        return -EIO;
    }
    fclose(file);

    calibration.turntable_scale_ppm = RTPA_MOTOR_SCALE_PPM_DEFAULT;
    calibration.linear_scale_ppm = RTPA_MOTOR_SCALE_PPM_DEFAULT;

    ret = parse_json_u32_after_key(json, "\"turntable_scale_ppm\"", &calibration.turntable_scale_ppm);
    if (ret == -ENOENT)
    {
        ret = scale_factor_to_ppm(json, "\"turntable\"", &calibration.turntable_scale_ppm);
    }
    if (ret != 0)
    {
        free(json);
        return ret;
    }

    ret = parse_json_u32_after_key(json, "\"linear_scale_ppm\"", &calibration.linear_scale_ppm);
    if (ret == -ENOENT)
    {
        ret = scale_factor_to_ppm(json, "\"linear\"", &calibration.linear_scale_ppm);
    }
    free(json);
    if (ret != 0)
    {
        return ret;
    }

    return rtpa_motor_set_calibration(ctx, &calibration);
}

static int simple_cmd(struct rtpa_motor_context *ctx, uint32_t cmd, uint32_t motor)
{
    struct rtpa_stepper_cmd req;

    memset(&req, 0, sizeof(req));
    req.cmd = cmd;
    req.motor = motor;
    req.can_bitrate = ctx->can_bitrate;
    return send_cmd(ctx, &req);
}

int rtpa_motor_enable(struct rtpa_motor_context *ctx, uint32_t motor)
{
    return simple_cmd(ctx, RTPA_STEPPER_CMD_ENABLE, motor);
}

int rtpa_motor_disable(struct rtpa_motor_context *ctx, uint32_t motor)
{
    return simple_cmd(ctx, RTPA_STEPPER_CMD_DISABLE, motor);
}

int rtpa_motor_stop(struct rtpa_motor_context *ctx, uint32_t motor)
{
    return simple_cmd(ctx, RTPA_STEPPER_CMD_STOP, motor);
}

int rtpa_motor_clear_error(struct rtpa_motor_context *ctx)
{
    return simple_cmd(ctx, RTPA_STEPPER_CMD_CLEAR_ERROR, RTPA_STEPPER_MOTOR_ALL);
}

int rtpa_motor_clear_error_axis(struct rtpa_motor_context *ctx, uint32_t motor)
{
    return simple_cmd(ctx, RTPA_STEPPER_CMD_CLEAR_ERROR, motor);
}

int rtpa_motor_set_zero(struct rtpa_motor_context *ctx, uint32_t motor)
{
    return simple_cmd(ctx, RTPA_STEPPER_CMD_SET_ZERO, motor);
}

int rtpa_motor_read_pos(struct rtpa_motor_context *ctx, uint32_t motor)
{
    return simple_cmd(ctx, RTPA_STEPPER_CMD_READ_POS, motor);
}

int rtpa_motor_home(struct rtpa_motor_context *ctx, uint32_t motor,
                    uint32_t current_ma, int64_t offset_counts, uint32_t timeout_ms)
{
    struct rtpa_stepper_cmd req;
    int ret;

    if (ctx == NULL)
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = RTPA_STEPPER_CMD_HOME;
    req.motor = motor;
    req.accel = UINT32_MAX;
    req.can_bitrate = ctx->can_bitrate;
    req.home_current_ma = current_ma;
    req.home_offset_counts = offset_counts;
    req.timeout_ms = (timeout_ms != 0U) ? timeout_ms : RTPA_MOTOR_DEFAULT_MOTION_TIMEOUT_MS;
    ret = send_cmd(ctx, &req);
    return (ret == 0) ? wait_stepper_motion_complete(ctx, motor, req.timeout_ms) : ret;
}

static int move_axis_async(struct rtpa_motor_context *ctx, uint32_t motor, uint32_t cmd,
                           int32_t mdeg, int32_t um, int64_t counts,
                           bool use_counts, uint32_t speed_rpm, uint32_t timeout_ms)
{
    struct rtpa_stepper_cmd req;

    if (ctx == NULL)
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = cmd;
    req.motor = motor;
    req.degrees_mdeg = (mdeg != 0) ? apply_calibration(mdeg, ctx->calibration.turntable_scale_ppm) : 0;
    req.linear_um = (um != 0) ? apply_calibration(um, ctx->calibration.linear_scale_ppm) : 0;
    req.flags = use_counts ? RTPA_STEPPER_CMD_FLAG_USE_COUNTS : 0U;
    req.position_counts = use_counts ? counts : 0;
    req.speed_rpm = speed_rpm;
    req.can_bitrate = ctx->can_bitrate;
    req.timeout_ms = (timeout_ms != 0U) ? timeout_ms : RTPA_MOTOR_DEFAULT_MOTION_TIMEOUT_MS;
    return send_cmd(ctx, &req);
}

int rtpa_motor_move_rel_angle_mdeg(struct rtpa_motor_context *ctx, uint32_t motor,
                                   int32_t mdeg, uint32_t speed_rpm, uint32_t timeout_ms)
{
    int ret = rtpa_motor_move_rel_angle_mdeg_async(ctx, motor, mdeg, speed_rpm, timeout_ms);
    return (ret == 0) ? wait_stepper_motion_complete(ctx, motor, timeout_ms) : ret;
}

int rtpa_motor_move_abs_angle_mdeg(struct rtpa_motor_context *ctx, uint32_t motor,
                                   int32_t mdeg, uint32_t speed_rpm, uint32_t timeout_ms)
{
    int ret = rtpa_motor_move_abs_angle_mdeg_async(ctx, motor, mdeg, speed_rpm, timeout_ms);
    return (ret == 0) ? wait_stepper_motion_complete(ctx, motor, timeout_ms) : ret;
}

int rtpa_motor_move_rel_linear_um(struct rtpa_motor_context *ctx, uint32_t motor,
                                  int32_t um, uint32_t speed_rpm, uint32_t timeout_ms)
{
    int ret = rtpa_motor_move_rel_linear_um_async(ctx, motor, um, speed_rpm, timeout_ms);
    return (ret == 0) ? wait_stepper_motion_complete(ctx, motor, timeout_ms) : ret;
}

int rtpa_motor_move_abs_linear_um(struct rtpa_motor_context *ctx, uint32_t motor,
                                  int32_t um, uint32_t speed_rpm, uint32_t timeout_ms)
{
    int ret = rtpa_motor_move_abs_linear_um_async(ctx, motor, um, speed_rpm, timeout_ms);
    return (ret == 0) ? wait_stepper_motion_complete(ctx, motor, timeout_ms) : ret;
}

int rtpa_motor_move_rel_counts(struct rtpa_motor_context *ctx, uint32_t motor,
                               int64_t counts, uint32_t speed_rpm, uint32_t timeout_ms)
{
    int ret = rtpa_motor_move_rel_counts_async(ctx, motor, counts, speed_rpm, timeout_ms);
    return (ret == 0) ? wait_stepper_motion_complete(ctx, motor, timeout_ms) : ret;
}

int rtpa_motor_move_abs_counts(struct rtpa_motor_context *ctx, uint32_t motor,
                               int64_t counts, uint32_t speed_rpm, uint32_t timeout_ms)
{
    int ret = rtpa_motor_move_abs_counts_async(ctx, motor, counts, speed_rpm, timeout_ms);
    return (ret == 0) ? wait_stepper_motion_complete(ctx, motor, timeout_ms) : ret;
}

int rtpa_motor_move_rel_angle_mdeg_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                         int32_t mdeg, uint32_t speed_rpm, uint32_t timeout_ms)
{
    return move_axis_async(ctx, motor, RTPA_STEPPER_CMD_MOVE_REL, mdeg, 0, 0, false, speed_rpm, timeout_ms);
}

int rtpa_motor_move_abs_angle_mdeg_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                         int32_t mdeg, uint32_t speed_rpm, uint32_t timeout_ms)
{
    return move_axis_async(ctx, motor, RTPA_STEPPER_CMD_MOVE_ABS, mdeg, 0, 0, false, speed_rpm, timeout_ms);
}

int rtpa_motor_move_rel_linear_um_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                        int32_t um, uint32_t speed_rpm, uint32_t timeout_ms)
{
    return move_axis_async(ctx, motor, RTPA_STEPPER_CMD_MOVE_REL, 0, um, 0, false, speed_rpm, timeout_ms);
}

int rtpa_motor_move_abs_linear_um_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                        int32_t um, uint32_t speed_rpm, uint32_t timeout_ms)
{
    return move_axis_async(ctx, motor, RTPA_STEPPER_CMD_MOVE_ABS, 0, um, 0, false, speed_rpm, timeout_ms);
}

int rtpa_motor_move_rel_counts_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                     int64_t counts, uint32_t speed_rpm, uint32_t timeout_ms)
{
    return move_axis_async(ctx, motor, RTPA_STEPPER_CMD_MOVE_REL, 0, 0, counts, true, speed_rpm, timeout_ms);
}

int rtpa_motor_move_abs_counts_async(struct rtpa_motor_context *ctx, uint32_t motor,
                                     int64_t counts, uint32_t speed_rpm, uint32_t timeout_ms)
{
    return move_axis_async(ctx, motor, RTPA_STEPPER_CMD_MOVE_ABS, 0, 0, counts, true, speed_rpm, timeout_ms);
}

int rtpa_gimbal_get_status(struct rtpa_motor_context *ctx, struct rtpa_gimbal_status_snapshot *status)
{
    uint32_t i;
    int ret;

    if ((ctx == NULL) || (status == NULL))
    {
        return -EINVAL;
    }
    ret = check_gimbal_magic(ctx);
    if (ret != 0)
    {
        return ret;
    }

    rtpa_barrier();
    status->heartbeat = ctx->gimbal->heartbeat;
    status->last_seq = ctx->gimbal->last_seq;
    status->last_ack = ctx->gimbal->last_ack;
    status->last_result = ctx->gimbal->last_result;
    status->last_error = ctx->gimbal->last_error;
    for (i = 0; i < RTPA_GIMBAL_AXIS_COUNT; i++)
    {
        memcpy(&status->axes[i],
               (const void *)&ctx->gimbal->axes[i],
               sizeof(status->axes[i]));
    }

    return 0;
}

static int gimbal_simple_cmd(struct rtpa_motor_context *ctx, uint32_t cmd, uint32_t axis)
{
    struct rtpa_gimbal_cmd req;

    if (ctx == NULL)
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = cmd;
    req.axis = axis;
    return send_gimbal_cmd(ctx, &req);
}

static int gimbal_move_cmd(struct rtpa_motor_context *ctx, uint32_t cmd, uint32_t axis,
                           int32_t target_mdeg, uint32_t interval_ms,
                           uint32_t velocity_dps, uint32_t power_mw,
                           uint32_t timeout_ms)
{
    struct rtpa_gimbal_cmd req;

    if (ctx == NULL)
    {
        return -EINVAL;
    }
    if (axis >= RTPA_GIMBAL_AXIS_COUNT)
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = cmd;
    req.axis = axis;
    req.target_mdeg = target_mdeg;
    req.interval_ms = interval_ms;
    req.velocity_dps = velocity_dps;
    req.power_mw = power_mw;
    req.timeout_ms = timeout_ms;
    return send_gimbal_cmd(ctx, &req);
}

int rtpa_gimbal_move_abs_mdeg(struct rtpa_motor_context *ctx, uint32_t axis,
                              int32_t target_mdeg, uint32_t interval_ms,
                              uint32_t velocity_dps, uint32_t power_mw,
                              uint32_t timeout_ms)
{
    int ret = rtpa_gimbal_move_abs_mdeg_async(ctx, axis, target_mdeg, interval_ms,
                                              velocity_dps, power_mw, timeout_ms);
    return (ret == 0) ? wait_gimbal_motion_complete(ctx, axis, timeout_ms) : ret;
}

int rtpa_gimbal_move_rel_mdeg(struct rtpa_motor_context *ctx, uint32_t axis,
                              int32_t delta_mdeg, uint32_t interval_ms,
                              uint32_t velocity_dps, uint32_t power_mw,
                              uint32_t timeout_ms)
{
    int ret = rtpa_gimbal_move_rel_mdeg_async(ctx, axis, delta_mdeg, interval_ms,
                                              velocity_dps, power_mw, timeout_ms);
    return (ret == 0) ? wait_gimbal_motion_complete(ctx, axis, timeout_ms) : ret;
}

int rtpa_gimbal_move_abs_mdeg_async(struct rtpa_motor_context *ctx, uint32_t axis,
                                    int32_t target_mdeg, uint32_t interval_ms,
                                    uint32_t velocity_dps, uint32_t power_mw,
                                    uint32_t timeout_ms)
{
    return gimbal_move_cmd(ctx, RTPA_GIMBAL_CMD_MOVE_ABS, axis,
                           target_mdeg, interval_ms, velocity_dps, power_mw, timeout_ms);
}

int rtpa_gimbal_move_rel_mdeg_async(struct rtpa_motor_context *ctx, uint32_t axis,
                                    int32_t delta_mdeg, uint32_t interval_ms,
                                    uint32_t velocity_dps, uint32_t power_mw,
                                    uint32_t timeout_ms)
{
    return gimbal_move_cmd(ctx, RTPA_GIMBAL_CMD_MOVE_REL, axis,
                           delta_mdeg, interval_ms, velocity_dps, power_mw, timeout_ms);
}

int rtpa_gimbal_stop(struct rtpa_motor_context *ctx, uint32_t axis)
{
    return gimbal_simple_cmd(ctx, RTPA_GIMBAL_CMD_STOP, axis);
}

int rtpa_gimbal_damping(struct rtpa_motor_context *ctx, uint32_t axis, uint32_t power_mw)
{
    struct rtpa_gimbal_cmd req;

    if ((ctx == NULL) || (axis >= RTPA_GIMBAL_AXIS_COUNT))
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = RTPA_GIMBAL_CMD_DAMPING;
    req.axis = axis;
    req.power_mw = power_mw;
    return send_gimbal_cmd(ctx, &req);
}

int rtpa_gimbal_wheel(struct rtpa_motor_context *ctx, uint32_t axis,
                      uint32_t method, uint32_t velocity_dps, uint32_t value)
{
    struct rtpa_gimbal_cmd req;

    if ((ctx == NULL) || (axis >= RTPA_GIMBAL_AXIS_COUNT))
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = RTPA_GIMBAL_CMD_WHEEL;
    req.axis = axis;
    req.flags = method;
    req.velocity_dps = velocity_dps;
    req.param_value = value;
    return send_gimbal_cmd(ctx, &req);
}

int rtpa_gimbal_read_angle(struct rtpa_motor_context *ctx, uint32_t axis)
{
    return gimbal_simple_cmd(ctx, RTPA_GIMBAL_CMD_READ_ANGLE, axis);
}

int rtpa_gimbal_clear_error(struct rtpa_motor_context *ctx, uint32_t axis)
{
    return gimbal_simple_cmd(ctx, RTPA_GIMBAL_CMD_CLEAR_ERROR, axis);
}

int rtpa_gimbal_read_param(struct rtpa_motor_context *ctx, uint32_t axis,
                           uint32_t param_id, uint32_t *value,
                           uint32_t *value_len, uint32_t timeout_ms)
{
    struct rtpa_gimbal_cmd req;
    int ret;

    if ((ctx == NULL) || (value == NULL) || (value_len == NULL) ||
        (axis >= RTPA_GIMBAL_AXIS_COUNT))
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = RTPA_GIMBAL_CMD_READ_PARAM;
    req.axis = axis;
    req.param_id = param_id;
    req.timeout_ms = timeout_ms;
    ret = send_gimbal_cmd(ctx, &req);
    if (ret != 0)
    {
        return ret;
    }

    *value = req.param_value;
    *value_len = req.param_len;
    return 0;
}

int rtpa_gimbal_write_param(struct rtpa_motor_context *ctx, uint32_t axis,
                            uint32_t param_id, uint32_t value,
                            uint32_t value_len, uint32_t timeout_ms)
{
    struct rtpa_gimbal_cmd req;

    if ((ctx == NULL) || (axis >= RTPA_GIMBAL_AXIS_COUNT) ||
        (value_len == 0U) || (value_len > 4U))
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = RTPA_GIMBAL_CMD_WRITE_PARAM;
    req.axis = axis;
    req.param_id = param_id;
    req.param_value = value;
    req.param_len = value_len;
    req.timeout_ms = timeout_ms;
    return send_gimbal_cmd(ctx, &req);
}

int rtpa_gimbal_set_id(struct rtpa_motor_context *ctx, uint32_t axis, uint32_t new_id)
{
    struct rtpa_gimbal_cmd req;

    if ((ctx == NULL) || (axis >= RTPA_GIMBAL_AXIS_COUNT) || (new_id > 255U))
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = RTPA_GIMBAL_CMD_SET_ID;
    req.axis = axis;
    req.param_value = new_id;
    return send_gimbal_cmd(ctx, &req);
}

int rtpa_gimbal_set_baud(struct rtpa_motor_context *ctx, uint32_t axis, uint32_t baudrate)
{
    struct rtpa_gimbal_cmd req;

    if ((ctx == NULL) || (axis >= RTPA_GIMBAL_AXIS_COUNT))
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = RTPA_GIMBAL_CMD_SET_BAUD;
    req.axis = axis;
    req.baudrate = baudrate;
    return send_gimbal_cmd(ctx, &req);
}

int rtpa_msh_exec(struct rtpa_motor_context *ctx, const char *command,
                  uint32_t timeout_ms, char *output, uint32_t output_size,
                  struct rtpa_msh_exec_result *result)
{
    volatile struct rtpa_msh_block *block;
    volatile uint8_t *remote_output;
    uint32_t seq;
    uint32_t command_len;
    uint32_t effective_timeout;
    uint32_t remote_len;
    uint32_t copy_len;
    int lock_fd = -1;
    int ret;

    if ((ctx == NULL) || (command == NULL) || (result == NULL))
    {
        return -EINVAL;
    }

    block = ctx->msh;
    if ((block == NULL) || (block->magic != RTPA_MSH_MAGIC))
    {
        return -ENODEV;
    }
    if ((block->version != RTPA_MSH_VERSION) || (block->size != RTPA_MSH_SIZE))
    {
        return -EPROTONOSUPPORT;
    }

    command_len = (uint32_t)strnlen(command, RTPA_MSH_CMD_MAX);
    if (command_len == 0U)
    {
        return -EINVAL;
    }
    if (command_len >= RTPA_MSH_CMD_MAX)
    {
        return -EMSGSIZE;
    }
    if ((output == NULL) && (output_size != 0U))
    {
        return -EINVAL;
    }

    effective_timeout = (timeout_ms != 0U) ? timeout_ms : ctx->timeout_ms;
    if (effective_timeout == 0U)
    {
        effective_timeout = RTPA_MOTOR_DEFAULT_TIMEOUT_MS;
    }

    ret = rtpa_msh_lock(&lock_fd, effective_timeout);
    if (ret != 0)
    {
        return ret;
    }

    rtpa_barrier();
    if ((block->status == RTPA_MSH_STATUS_BUSY) || (block->seq != block->ack))
    {
        ret = -EBUSY;
        goto out_unlock;
    }
    if ((block->output_offset < RTPA_SHM_HEADER_SIZE) ||
        (block->output_size == 0U) ||
        ((uint64_t)block->output_offset + (uint64_t)block->output_size > (uint64_t)ctx->shm_size))
    {
        ret = -EINVAL;
        goto out_unlock;
    }

    remote_output = ctx->base + block->output_offset;
    seq = next_msh_seq(block);
    memset(result, 0, sizeof(*result));
    rtpa_volatile_memzero(block->cmd, RTPA_MSH_CMD_MAX);
    rtpa_volatile_memzero(remote_output, block->output_size);
    rtpa_volatile_memcpy_to(block->cmd, command, command_len);
    block->cmd_len = command_len;
    block->output_len = 0U;
    block->truncated = 0U;
    block->flags = 0U;
    block->result = 0;
    block->last_error = 0U;
    block->timeout_ms = effective_timeout;
    block->status = RTPA_MSH_STATUS_PENDING;
    rtpa_barrier();
    block->seq = seq;
    rtpa_barrier();

    if (wait_msh_ack(block, seq, effective_timeout) != 0)
    {
        ret = -ETIMEDOUT;
        goto out_unlock;
    }

    rtpa_barrier();
    result->status = block->status;
    result->result = block->result;
    result->flags = block->flags;
    result->output_len = block->output_len;
    result->truncated = block->truncated;
    result->started_tick = block->started_tick;
    result->finished_tick = block->finished_tick;
    result->timeout_ms = block->timeout_ms;

    if ((output != NULL) && (output_size > 0U))
    {
        remote_len = block->output_len;
        if (remote_len >= block->output_size)
        {
            remote_len = block->output_size - 1U;
        }
        copy_len = (remote_len >= output_size) ? (output_size - 1U) : remote_len;
        rtpa_volatile_memcpy_from(output, remote_output, copy_len);
        output[copy_len] = '\0';
    }

    ret = 0;

out_unlock:
    rtpa_msh_unlock(lock_fd);
    return ret;
}

int rtpa_msh_read_console_log(struct rtpa_motor_context *ctx, char *output,
                              uint32_t output_size, uint32_t *write_seq,
                              uint32_t *dropped)
{
    volatile struct rtpa_msh_block *block;
    volatile uint8_t *remote_output;
    uint32_t size;
    uint32_t write;
    uint32_t available;
    uint32_t copy_len;
    uint32_t start;
    uint32_t i;

    if ((ctx == NULL) || (output == NULL) || (output_size == 0U))
    {
        return -EINVAL;
    }

    block = ctx->msh;
    if ((block == NULL) || (block->magic != RTPA_MSH_MAGIC))
    {
        return -ENODEV;
    }
    if ((block->version != RTPA_MSH_VERSION) || (block->size != RTPA_MSH_SIZE))
    {
        return -EPROTONOSUPPORT;
    }

    rtpa_barrier();
    size = block->console_size;
    if ((block->console_offset < RTPA_SHM_HEADER_SIZE) ||
        (size == 0U) ||
        ((uint64_t)block->console_offset + (uint64_t)size > (uint64_t)ctx->shm_size))
    {
        output[0] = '\0';
        return -ENODATA;
    }

    write = block->console_write;
    available = (write < size) ? write : size;
    copy_len = available;
    if (copy_len >= output_size)
    {
        copy_len = output_size - 1U;
    }
    start = write - copy_len;
    remote_output = ctx->base + block->console_offset;
    for (i = 0; i < copy_len; i++)
    {
        output[i] = (char)remote_output[(start + i) % size];
    }
    output[copy_len] = '\0';

    if (write_seq != NULL)
    {
        *write_seq = write;
    }
    if (dropped != NULL)
    {
        *dropped = block->console_dropped;
    }

    return 0;
}

int rtpa_linkage_get_status(struct rtpa_motor_context *ctx, struct rtpa_linkage_status *status)
{
    uint32_t attempt;
    uint32_t seq_before;
    uint32_t seq_after;
    int ret;

    if ((ctx == NULL) || (status == NULL))
    {
        return -EINVAL;
    }

    ret = check_linkage_magic(ctx);
    if (ret != 0)
    {
        return ret;
    }

    for (attempt = 0U; attempt < RTPA_LINKAGE_SNAPSHOT_RETRIES; ++attempt)
    {
        seq_before = ctx->linkage->status.update_seq;
        rtpa_barrier();
        if ((seq_before & 1U) != 0U)
        {
            continue;
        }
        rtpa_volatile_memcpy_from(status, &ctx->linkage->status, sizeof(*status));
        rtpa_barrier();
        seq_after = ctx->linkage->status.update_seq;
        if ((seq_before == seq_after) && ((seq_after & 1U) == 0U))
        {
            ret = rtpa_linkage_status_invariants(status);
            if (ret == 0)
            {
                return 0;
            }
        }
    }

    return -EAGAIN;
}

int rtpa_linkage_start_scan4(struct rtpa_motor_context *ctx, uint32_t capture_timeout_ms)
{
    struct rtpa_linkage_cmd req;

    if (ctx == NULL)
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = RTPA_LINKAGE_CMD_START_SCAN4;
    req.task_type = RTPA_LINKAGE_TASK_SCAN4;
    req.timeout_ms = capture_timeout_ms;
    return send_linkage_cmd(ctx, &req);
}

int rtpa_linkage_abort(struct rtpa_motor_context *ctx)
{
    struct rtpa_linkage_cmd req;

    if (ctx == NULL)
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = RTPA_LINKAGE_CMD_ABORT;
    return send_linkage_cmd(ctx, &req);
}

int rtpa_linkage_mark_capture_done(struct rtpa_motor_context *ctx, uint32_t capture_ready_seq)
{
    struct rtpa_linkage_cmd req;

    if (ctx == NULL)
    {
        return -EINVAL;
    }

    memset(&req, 0, sizeof(req));
    req.cmd = RTPA_LINKAGE_CMD_CAPTURE_DONE;
    req.capture_done_seq = capture_ready_seq;
    return send_linkage_cmd(ctx, &req);
}
