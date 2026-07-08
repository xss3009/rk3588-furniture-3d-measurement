import os
import sys

from building import *


def _normalize_exec_path(path):
    if not path:
        return path
    if not path.endswith(os.sep):
        return path + os.sep
    return path


def _toolchain_has_gcc(path):
    if not path:
        return False
    return os.path.isfile(os.path.join(path, 'aarch64-none-elf-gcc'))


def _detect_exec_path():
    candidates = []

    env_exec = os.getenv('RTT_EXEC_PATH')
    if env_exec:
        candidates.append(env_exec)

    home = os.path.expanduser('~')
    candidates.extend([
        os.path.join(home, 'RK', 'toolchains', 'gcc-arm-10.3-2021.07-x86_64-aarch64-none-elf', 'bin'),
        os.path.join(home, 'RK', 'toolchains', 'arm-gnu-toolchain-13.2.Rel1-x86_64-aarch64-none-elf', 'bin'),
        os.path.join(home, 'toolchains', 'gcc-arm-10.3-2021.07-x86_64-aarch64-none-elf', 'bin'),
        os.path.join(home, 'toolchains', 'arm-gnu-toolchain-13.2.Rel1-x86_64-aarch64-none-elf', 'bin'),
    ])

    if 'RTT_ROOT' in os.environ:
        rtt_root = os.environ['RTT_ROOT']
    else:
        rtt_root = r'../../..'
    candidates.extend([
        os.path.join(rtt_root, '..', 'toolchains', 'gcc-arm-10.3-2021.07-x86_64-aarch64-none-elf', 'bin'),
        os.path.join(rtt_root, '..', 'toolchains', 'arm-gnu-toolchain-13.2.Rel1-x86_64-aarch64-none-elf', 'bin'),
    ])

    for path in candidates:
        if _toolchain_has_gcc(path):
            return _normalize_exec_path(path)

    if candidates:
        return _normalize_exec_path(candidates[0])

    return ''

# toolchains options
ARCH        ='aarch64'
CPU         ='cortex-a'
CROSS_TOOL  ='gcc'

if os.getenv('RTT_ROOT'):
    RTT_ROOT = os.getenv('RTT_ROOT')
else:
    RTT_ROOT = r'../../..'

if os.getenv('RTT_CC'):
    CROSS_TOOL = os.getenv('RTT_CC')

PLATFORM    = 'gcc'
EXEC_PATH   = _normalize_exec_path(_detect_exec_path())

BUILD = 'release'

if os.getenv('RTT_EXEC_PATH'):
    EXEC_PATH = _normalize_exec_path(os.getenv('RTT_EXEC_PATH'))

if PLATFORM == 'gcc':
    PREFIX = 'aarch64-none-elf-'
    CC      = PREFIX + 'gcc'
    CXX     = PREFIX + 'g++'
    AS      = PREFIX + 'gcc'
    AR      = PREFIX + 'ar'
    LINK    = PREFIX + 'gcc'
    TARGET_EXT = 'elf'
    SIZE    = PREFIX + 'size'
    OBJDUMP = PREFIX + 'objdump'
    OBJCPY  = PREFIX + 'objcopy'

    DEVICE = ' -mcpu=cortex-a55+crypto+fp16 -ffast-math'
    CFLAGS = DEVICE + ' -std=gnu99 -Wall -g -Wno-stringop-truncation -D__aarch64__ -D__RT_THREAD__'
    AFLAGS = DEVICE + ' -c -x assembler-with-cpp -D__ASSEMBLY__'
    LINK_SCRIPT = 'gcc_arm.ld.S'
    LFLAGS  = DEVICE + ' -lm -lgcc -lc' + ' -nostartfiles -Wl,--gc-sections,-Map=rtthread.map,-cref,-u,system_vectors -T gcc_arm.ld'
    CPATH   = ''
    LPATH   = ''

    if BUILD == 'debug':
        CFLAGS += ' -O0 -gdwarf-2'
        AFLAGS += ' -gdwarf-2'
    else:
        CFLAGS += ' -O2 -g'

    if os.getenv('RTT_PRMEM_BASE'):
        PRMEM_BASE = os.getenv('RTT_PRMEM_BASE')
    else:
        PRMEM_BASE = 0x01800000

    if os.getenv('RTT_PRMEM_SIZE'):
        PRMEM_SIZE = os.getenv('RTT_PRMEM_SIZE')
    else:
        PRMEM_SIZE = 0x00800000

    if os.getenv('RTT_SHMEM_BASE'):
        SHMEM_BASE = os.getenv('RTT_SHMEM_BASE')
    else:
        SHMEM_BASE = 0x07800000

    if os.getenv('RTT_SHMEM_SIZE'):
        SHMEM_SIZE = os.getenv('RTT_SHMEM_SIZE')
    else:
        SHMEM_SIZE = 0x00400000

    if os.getenv('LINUX_RPMSG_BASE'):
        LINUX_RPMSG_BASE = os.getenv('LINUX_RPMSG_BASE')
    else:
        LINUX_RPMSG_BASE = 0x07c00000

    if os.getenv('LINUX_RPMSG_SIZE'):
        LINUX_RPMSG_SIZE = os.getenv('LINUX_RPMSG_SIZE')
    else:
        LINUX_RPMSG_SIZE = 0x00500000

    CUR_CPU = os.getenv('CUR_CPU')
    if CUR_CPU == '1':
        CFLAGS += ' -DPRIMARY_CPU'

    CFLAGS += ' -DFIRMWARE_BASE={a} -DDRAM_SIZE={b} -DSHMEM_BASE={c} -DSHMEM_SIZE={d} -DLINUX_RPMSG_BASE={e} -DLINUX_RPMSG_SIZE={f}'.format(a=PRMEM_BASE, b=PRMEM_SIZE, c=SHMEM_BASE, d=SHMEM_SIZE, e=LINUX_RPMSG_BASE, f=LINUX_RPMSG_SIZE)


    CXXFLAGS = CFLAGS

    DUMP_ACTION = OBJDUMP + ' -D -S $TARGET > rtt.asm\n'
    POST_ACTION = OBJCPY + ' -O binary $TARGET rtthread.bin\n' + SIZE + ' $TARGET \n'
