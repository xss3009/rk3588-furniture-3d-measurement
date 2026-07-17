$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$sdkRoot = Resolve-RtpaSdkRoot -StartPath $PSScriptRoot -RequiredPath @(
    'build.sh',
    'kernel-6.1\Makefile',
    'u-boot\Makefile',
    'rtos\Kconfig'
) -AllowMissing
if ($null -eq $sdkRoot) {
    Write-Host 'SKIP: LubanCat AMP integration test requires a complete Linux/RTOS SDK tree.'
    return
}
$rtosRoot = Join-Path $sdkRoot 'rtos'
$chipDir = Join-Path $sdkRoot 'device\rockchip\.chips\rk3588'
$dtsDir = Join-Path $sdkRoot 'kernel-6.1\arch\arm64\boot\dts\rockchip'

$ampDefconfigPath = Join-Path $chipDir 'LubanCat_rk3588_ubuntu_linux6.1_xfce_amp_defconfig'
$amp5BaseDtsPath = Join-Path $dtsDir 'rk3588-lubancat-5.dts'
$amp5DtsPath = Join-Path $dtsDir 'rk3588-lubancat-5-linux-amp.dts'
$amp5ioDtsPath = Join-Path $dtsDir 'rk3588-lubancat-5io-linux-amp.dts'
$makefilePath = Join-Path $dtsDir 'Makefile'
$parameterPath = Join-Path $chipDir 'parameter-amp.txt'
$rootfsImagePath = Join-Path $sdkRoot 'ubuntu22.04\ubuntu-rk3588-xfce-rootfs.img'
$ampItsPath = Join-Path $chipDir 'amp_linux.its'
$rtBuildScriptPath = Join-Path $rtosRoot 'bsp\rockchip\rk3588-64\build.sh'
$rtConfigPath = Join-Path $rtosRoot 'bsp\rockchip\rk3588-64\rtconfig.py'
$rtGenVersionPath = Join-Path $rtosRoot 'tools\genversion.py'
$uBootSysmemPath = Join-Path $sdkRoot 'u-boot\lib\sysmem.c'
$uBootAmpPath = Join-Path $sdkRoot 'u-boot\drivers\cpu\rockchip_amp.c'
$rootfsOverlayBootInitPath = Join-Path $sdkRoot 'ubuntu22.04\overlay\etc\init.d\boot_init.sh'
$rootfsBinaryBootInitPath = Join-Path $sdkRoot 'ubuntu22.04\binary\etc\init.d\boot_init.sh'
$amp5UenvPath = Join-Path $sdkRoot 'kernel-6.1\extboot\uEnv\uEnvLubanCat5AMP.txt'
$amp5ioUenvPath = Join-Path $sdkRoot 'kernel-6.1\extboot\uEnv\uEnvLubanCat5IOAMP.txt'
$rootfsBinaryAmp5UenvPath = Join-Path $sdkRoot 'ubuntu22.04\binary\boot\uEnv\uEnvLubanCat5AMP.txt'
$rootfsBinaryAmp5ioUenvPath = Join-Path $sdkRoot 'ubuntu22.04\binary\boot\uEnv\uEnvLubanCat5IOAMP.txt'
$rootfsFwupdI2cPath = Join-Path $sdkRoot 'ubuntu22.04\binary\usr\lib\modules-load.d\fwupd-i2c.conf'
$rootfsOverlayRkwifibtPath = Join-Path $sdkRoot 'ubuntu22.04\overlay\etc\systemd\system\network-online.target.wants\rkwifibt.service'
$rootfsBinaryRkwifibtPath = Join-Path $sdkRoot 'ubuntu22.04\binary\etc\systemd\system\network-online.target.wants\rkwifibt.service'
$firmwareSha256Path = Join-Path $sdkRoot 'output\firmware\SHA256SUMS.txt'

function Read-Required($Path, $Name) {
    if (!(Test-Path $Path)) {
        throw "$Name is missing: $Path"
    }

    return Get-Content $Path -Raw
}

function Require-Text($Text, $Pattern, $Message) {
    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

$defconfig = Read-Required $ampDefconfigPath 'LubanCat RK3588 AMP defconfig'
$amp5Base = Read-Required $amp5BaseDtsPath 'LubanCat 5 base DTS'
$amp5 = Read-Required $amp5DtsPath 'LubanCat 5 AMP DTS'
$amp5io = Read-Required $amp5ioDtsPath 'LubanCat 5IO AMP DTS'
$makefile = Read-Required $makefilePath 'RK3588 DTS Makefile'
$parameter = Read-Required $parameterPath 'RK3588 AMP parameter'
$ampIts = Read-Required $ampItsPath 'RK3588 AMP FIT source'
$rtBuildScript = Read-Required $rtBuildScriptPath 'RT-Thread RK3588 build script'
$rtConfig = Read-Required $rtConfigPath 'RT-Thread RK3588 rtconfig'
$rtGenVersion = Read-Required $rtGenVersionPath 'RT-Thread auto version generator'
$uBootSysmem = Read-Required $uBootSysmemPath 'Rockchip U-Boot sysmem allocator'
$uBootAmp = Read-Required $uBootAmpPath 'Rockchip U-Boot AMP loader'
$rootfsOverlayBootInit = Read-Required $rootfsOverlayBootInitPath 'Ubuntu 22.04 boot_init overlay'
$rootfsBinaryBootInit = Read-Required $rootfsBinaryBootInitPath 'Ubuntu 22.04 boot_init binary'
$amp5Uenv = Read-Required $amp5UenvPath 'LubanCat 5 AMP uEnv'
$amp5ioUenv = Read-Required $amp5ioUenvPath 'LubanCat 5IO AMP uEnv'
$rootfsBinaryAmp5Uenv = Read-Required $rootfsBinaryAmp5UenvPath 'binary rootfs LubanCat 5 AMP uEnv'
$rootfsBinaryAmp5ioUenv = Read-Required $rootfsBinaryAmp5ioUenvPath 'binary rootfs LubanCat 5IO AMP uEnv'

Require-Text $defconfig 'RK_UBOOT_CFG_FRAGMENTS="rk-amp"' 'AMP defconfig must include the U-Boot rk-amp fragment.'
Require-Text $defconfig 'RK_AMP=y' 'AMP defconfig must enable RK_AMP.'
Require-Text $defconfig 'RK_AMP_RTT_TARGET="rk3588-64"' 'AMP defconfig must target the rk3588-64 RTOS BSP.'
Require-Text $defconfig 'RK_AMP_FIT_ITS="amp_linux\.its"' 'AMP defconfig must reuse amp_linux.its.'
Require-Text $defconfig 'RK_KERNEL_DTS_NAME="rk3588-lubancat-5-linux-amp"' 'AMP defconfig must point at the LubanCat 5 AMP DTS by default.'
Require-Text $defconfig 'RK_PARAMETER="parameter-amp\.txt"' 'AMP defconfig must use parameter-amp.txt.'
Require-Text $defconfig 'RK_USE_FIT_IMG=y' 'AMP defconfig must build FIT images.'

foreach ($name in @('LubanCat 5', 'LubanCat 5IO')) {
    $dts = if ($name -eq 'LubanCat 5') { $amp5 } else { $amp5io }
    $include = if ($name -eq 'LubanCat 5') { 'rk3588-lubancat-5\.dts' } else { 'rk3588-lubancat-5io\.dts' }

    Require-Text $dts "#include `"$include`"" "$name AMP DTS must include its base board DTS."
    Require-Text $dts '#include "rk3588-amp\.dtsi"' "$name AMP DTS must include rk3588-amp.dtsi."
    Require-Text $dts '/delete-node/\s*&cpu_l3' "$name AMP DTS must delete cpu_l3 from Linux."
    Require-Text $dts '/delete-node/\s*core3' "$name AMP DTS must remove CPU map core3."
    Require-Text $dts 'amp_reserved:\s*amp@1800000' "$name AMP DTS must reserve the verified CPU3 RT load address."
    Require-Text $dts 'reg\s*=\s*<0x0 0x01800000 0x0 0x00800000>' "$name AMP DTS must reserve 0x01800000..0x01ffffff for RT-Thread."
    Require-Text $dts 'no-map' "$name AMP DTS reserved memory must be no-map."
    Require-Text $dts '&arm_pmu' "$name AMP DTS must adjust PMU interrupt affinity."
    Require-Text $dts '&pwm0\s*\{[\s\S]*pinctrl-0\s*=\s*<&pwm0m2_pins>[\s\S]*status\s*=\s*"disabled"' "$name AMP DTS must document PWM0 M2 and keep Linux from owning PWM0."
    Require-Text $dts '&pwm1\s*\{[\s\S]*pinctrl-0\s*=\s*<&pwm1m2_pins>[\s\S]*status\s*=\s*"disabled"' "$name AMP DTS must document PWM1 M2 and keep Linux from owning PWM1."
    Require-Text $dts '&backlight_dsi0\s*\{[\s\S]*status\s*=\s*"disabled"' "$name AMP DTS must disable DSI0 backlight PWM consumer."
    Require-Text $dts '&backlight_dsi1\s*\{[\s\S]*status\s*=\s*"disabled"' "$name AMP DTS must disable DSI1 backlight PWM consumer."
}

Require-Text $amp5io '&vcc5v0_usb20_host\s*\{[\s\S]*status\s*=\s*"disabled"' 'LubanCat 5IO AMP DTS must disable the USB20 host regulator that owns GPIO2_C3 / motor0 DIR.'
Require-Text $amp5io '&u2phy2_host\s*\{[\s\S]*status\s*=\s*"disabled"' 'LubanCat 5IO AMP DTS must disable the USB20 host PHY that depends on GPIO2_C3 power enable.'
Require-Text $amp5io '&usb_host0_ehci\s*\{[\s\S]*status\s*=\s*"disabled"' 'LubanCat 5IO AMP DTS must disable USB host0 EHCI when its power-enable GPIO is reassigned.'
Require-Text $amp5io '&usb_host0_ohci\s*\{[\s\S]*status\s*=\s*"disabled"' 'LubanCat 5IO AMP DTS must disable USB host0 OHCI when its power-enable GPIO is reassigned.'
Require-Text $amp5io '&pcie3x4\s*\{[\s\S]*status\s*=\s*"disabled"' 'LubanCat 5IO AMP DTS must disable M.2 PCIe that owns GPIO4_B6 / motor1 DIR.'
Require-Text $amp5io '#include "rk3588-lubancat-5io-hdmi0-vp0\.dtsi"' 'LubanCat 5IO AMP DTS must enable HDMI0 VP0 for the Ubuntu desktop image.'
Require-Text $amp5io '#include "rk3588-lubancat-5io-dp0-vp1\.dtsi"' 'LubanCat 5IO AMP DTS must enable DP0 VP1 to match the board display defaults.'
Require-Text $amp5io '#include "rk3588-lubancat-5io-hdmi1-vp2\.dtsi"' 'LubanCat 5IO AMP DTS must enable HDMI1 VP2 to match the board display defaults.'
Require-Text $amp5io 'embedfire,amp-dtb-build\s*=\s*"rk3588-lubancat-5io-amp-ubuntu22\.04-8g-led-timer-20260614"' 'LubanCat 5IO AMP DTS must carry a unique build marker for board-side DTB verification.'
Require-Text $amp5io '&sys_led\s*\{[\s\S]*linux,default-trigger\s*=\s*"timer"' 'LubanCat 5IO AMP DTS must default sys_led to timer so board-side LED/DTS binding is visible.'
Require-Text $amp5io '&backlight_dsi0\s*\{[\s\S]*status\s*=\s*"disabled"' 'LubanCat 5IO AMP DTS must keep DSI0 disabled because its power/backlight pins conflict with AMP UART/PWM ownership.'
Require-Text $amp5io '&backlight_dsi1\s*\{[\s\S]*status\s*=\s*"disabled"' 'LubanCat 5IO AMP DTS must keep DSI1 disabled because its power/backlight pins conflict with AMP UART/PWM ownership.'

Require-Text $amp5 '#include "rk3588-lubancat-5-hdmi0-vp0\.dtsi"' 'LubanCat 5 AMP DTS must enable HDMI0 VP0 for the Ubuntu desktop image.'
Require-Text $amp5 '#include "rk3588-lubancat-5-dp0-vp1\.dtsi"' 'LubanCat 5 AMP DTS must enable DP0 VP1 to match the board display defaults.'
Require-Text $amp5 '#include "rk3588-lubancat-5-hdmi1-vp2\.dtsi"' 'LubanCat 5 AMP DTS must enable HDMI1 VP2 to match the board display defaults.'
Require-Text $amp5 'embedfire,amp-dtb-build\s*=\s*"rk3588-lubancat-5-v2-amp-rtl8852be-fe190000-clean-20260707"' 'LubanCat 5 AMP DTS must carry the current RK3588 V2 RTL8852BE build marker for board-side DTB verification.'
Require-Text $amp5 '&sys_led\s*\{[\s\S]*linux,default-trigger\s*=\s*"timer"' 'LubanCat 5 AMP DTS must default sys_led to timer so board-side LED/DTS binding is visible.'
Require-Text $amp5Base 'gpios\s*=\s*<&gpio0 RK_PD3 GPIO_ACTIVE_LOW>' 'LubanCat 5 base DTS must map sys_led to SYS_LED on GPIO0_D3, active low.'

Require-Text $parameter '0x01c00000@0x0007e000\(rootfs\)' 'AMP parameter rootfs partition must remain at least 8GiB; current layout keeps about 14GiB for rootfs.'

Require-Text $ampIts 'load\s*=\s*<0x01800000>' 'AMP FIT must load RT-Thread at the verified CPU3 address 0x01800000.'
Require-Text $ampIts 'description\s*=\s*"rtthread-cpu3"' 'AMP FIT firmware description must identify RT-Thread CPU3, not the old bare-mental-cpu3 label.'
if ($ampIts -match 'bare-mental-cpu3') {
    throw 'AMP FIT must not keep the misleading bare-mental-cpu3 description for the RK3588 RT-Thread image.'
}
Require-Text $ampIts 'rpmsg_base\s*=\s*<0x07c00000>' 'AMP FIT must keep Linux rpmsg base at 0x07c00000.'
Require-Text $ampIts 'rpmsg_size\s*=\s*<0x00500000>' 'AMP FIT must keep Linux rpmsg size at 0x00500000.'
Require-Text $rtBuildScript 'export LINUX_RPMSG_BASE=0x07c00000' 'RT-Thread build.sh must use the same Linux rpmsg base as AMP FIT/DTS.'
Require-Text $rtBuildScript 'export LINUX_RPMSG_SIZE=0x00500000' 'RT-Thread build.sh must use the same Linux rpmsg size as AMP FIT/DTS.'
Require-Text $rtBuildScript 'set -euo pipefail' 'RT-Thread build.sh must fail the build when scons or toolchain setup fails.'
Require-Text $rtBuildScript 'DEFAULT_RTT_EXEC_PATH=/home/xss/RK/toolchains/gcc-arm-10\.3-2021\.07-x86_64-aarch64-none-elf/bin' 'RT-Thread build.sh must find the local bare-metal AArch64 toolchain used by this SDK workspace.'
Require-Text $rtBuildScript 'cp \$CUR_DIR/rtthread\.bin \$IMAGE/rtt\$1\.bin' 'RT-Thread build.sh must copy rtthread.bin to Image instead of moving away the BSP artifact.'
Require-Text $rtConfig 'LINUX_RPMSG_SIZE = 0x00500000' 'RT-Thread rtconfig.py fallback must use the same Linux rpmsg size as AMP FIT/DTS.'
Require-Text $rtGenVersion 'subprocess\.DEVNULL' 'RT-Thread version generator must suppress git fatal noise when building from a non-git SDK export.'
Require-Text $rtGenVersion "return 'nogit'" 'RT-Thread version generator must write a deterministic fallback version outside a git worktree.'

Require-Text $uBootAmp 'sysmem_alloc_base_by_name\s*\(\s*desc' 'Rockchip AMP loader must keep registering AMP firmware by its FIT description.'
Require-Text $uBootSysmem 'sysmem_name_can_overlap_kmem' 'U-Boot sysmem must classify AMP firmware allocations before checking kernel reserved-memory overlap.'
Require-Text $uBootSysmem 'rtthread-' 'U-Boot sysmem must treat the RK3588 RT-Thread firmware description as reserved-memory-overlappable.'
Require-Text $uBootSysmem 'bare-mental-' 'U-Boot sysmem must treat Rockchip AMP bare-mental firmware descriptions as reserved-memory-overlappable.'
Require-Text $uBootSysmem 'bare-metal-' 'U-Boot sysmem must treat older bare-metal firmware descriptions as reserved-memory-overlappable.'
Require-Text $uBootSysmem 'attr\.flags\s*\|=\s*F_KMEM_CAN_OVERLAP' 'U-Boot sysmem must allow AMP firmware allocations to overlap their protective kernel reserved-memory nodes.'
Require-Text $rootfsOverlayBootInit 'rk3588-lubancat-5-linux-amp\.dtb' 'Ubuntu 22.04 MOTD board info must report the AMP DTB when booted with the LubanCat-5 AMP device tree.'
Require-Text $rootfsBinaryBootInit 'rk3588-lubancat-5-linux-amp\.dtb' 'Ubuntu 22.04 binary rootfs boot_init must include the AMP DTB MOTD fix before packaging.'
Require-Text $rootfsOverlayBootInit 'BOARD_uEnv=''uEnvLubanCat5AMP\.txt''' 'Ubuntu 22.04 boot_init overlay must select the LubanCat 5 AMP uEnv after AMP DTB detection.'
Require-Text $rootfsBinaryBootInit 'BOARD_uEnv=''uEnvLubanCat5AMP\.txt''' 'Ubuntu 22.04 binary boot_init must select the LubanCat 5 AMP uEnv after AMP DTB detection.'
Require-Text $rootfsOverlayBootInit 'print_board_info' 'Ubuntu 22.04 boot_init overlay must print board info after AMP overrides are applied.'
Require-Text $rootfsBinaryBootInit 'print_board_info' 'Ubuntu 22.04 binary boot_init must print board info after AMP overrides are applied.'

foreach ($uenv in @($amp5Uenv, $amp5ioUenv, $rootfsBinaryAmp5Uenv, $rootfsBinaryAmp5ioUenv)) {
    Require-Text $uenv 'uname_r=6\.1\.99-rk3588-amp' 'AMP uEnv must not use the stale RK356x kernel release label.'
    Require-Text $uenv 'enable_uboot_overlays=0' 'AMP uEnv must disable U-Boot overlays to avoid Linux reassigning AMP-owned pins.'
    if ($uenv -match 'rk3568|rk356x|rk3566|dtoverlay=/.+') {
        throw 'AMP uEnv must not contain RK356x/RK3568 overlay leftovers.'
    }
}

if (Test-Path $rootfsFwupdI2cPath) {
    throw "Ubuntu 22.04 binary rootfs must not ask systemd-modules-load to load built-in i2c_dev: $rootfsFwupdI2cPath"
}

if (Test-Path $rootfsOverlayRkwifibtPath) {
    throw "Ubuntu 22.04 overlay must not enable missing rkwifibt.service when RK_WIFIBT is disabled: $rootfsOverlayRkwifibtPath"
}

if (Test-Path $rootfsBinaryRkwifibtPath) {
    throw "Ubuntu 22.04 binary rootfs must not enable missing rkwifibt.service when RK_WIFIBT is disabled: $rootfsBinaryRkwifibtPath"
}

if (!(Test-Path $rootfsImagePath)) {
    throw "Ubuntu 22.04 XFCE rootfs image is missing: $rootfsImagePath"
}

$rootfsImage = Get-Item $rootfsImagePath
$minRootfsBytes = 8GB
if ($rootfsImage.Length -lt $minRootfsBytes) {
    throw "Ubuntu 22.04 XFCE rootfs image must be expanded to at least 8GiB. Current size: $($rootfsImage.Length) bytes."
}

Require-Text $makefile 'dtb-\$\(CONFIG_CPU_RK3588\) \+= rk3588-lubancat-5-linux-amp\.dtb' 'Makefile must build the LubanCat 5 AMP dtb.'
Require-Text $makefile 'dtb-\$\(CONFIG_CPU_RK3588\) \+= rk3588-lubancat-5io-linux-amp\.dtb' 'Makefile must build the LubanCat 5IO AMP dtb.'

if (Test-Path $firmwareSha256Path) {
    $firmwareSha256 = Get-Content $firmwareSha256Path -Raw
    Require-Text $firmwareSha256 'update\.img' 'Firmware SHA256SUMS must describe the current RK3588 update.img.'
    Require-Text $firmwareSha256 'MiniLoaderAll\.bin' 'Firmware SHA256SUMS must describe the current RK3588 MiniLoaderAll.bin.'
    Require-Text $firmwareSha256 'rootfs\.img' 'Firmware SHA256SUMS must describe the current RK3588 rootfs.img.'
    Require-Text $firmwareSha256 'amp\.img' 'Firmware SHA256SUMS must describe the current RK3588 amp.img.'

    if ($firmwareSha256 -match 'rk3568|rk3568-32|rk356x') {
        throw "Firmware SHA256SUMS must not contain stale RK3568 entries: $firmwareSha256Path"
    }
}

Write-Host 'RK3588 LubanCat AMP SDK static tests passed.'
