$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$sdkRoot = Resolve-RtpaSdkRoot -StartPath $PSScriptRoot -RequiredPath 'device\rockchip\.chips\rk3588\amp_linux.its'
$script = Get-Content -Raw -LiteralPath (Join-Path $root 'mkimage.sh')
$defaultIts = Get-Content -Raw -LiteralPath (Join-Path $sdkRoot 'device\rockchip\.chips\rk3588\amp_linux.its')

if ($script -notmatch 'ITS=\$\{1:-\$IMAGE/amp_linux\.its\}') {
    throw 'The delivery build must default to the Linux-coordinated amp_linux.its contract.'
}

if ($script -notmatch 'IMAGE_ENTRY_COUNT=\$\(awk') {
    throw 'mkimage.sh must parse and count every direct child of the ITS images block.'
}
if ($script -notmatch 'IMAGE_ENTRY_COUNT"\s+-ne\s+1') {
    throw 'mkimage.sh must reject any FIT containing more than one image entry.'
}
if ($script -notmatch 'AMP3_NODE_COUNT"\s+-ne\s+1') {
    throw 'mkimage.sh must require exactly one amp3 payload.'
}
if ($script -notmatch 'exactly one amp3 image and no kernel, ramdisk, or other payload') {
    throw 'mkimage.sh rejection must clearly identify the CPU3-only FIT requirement.'
}
if ($script -notmatch 'LINUX_NODE_COUNT=') {
    throw 'mkimage.sh must reject an override ITS that omits the conf/linux node.'
}
if ($script -notmatch 'LINUX_LOAD=') {
    throw 'mkimage.sh must validate the Linux uncompressed kernel load address.'
}
if ($script -notmatch 'LINUX_LOAD_C=') {
    throw 'mkimage.sh must validate the Linux compressed kernel load address.'
}
if ($script -notmatch '0x02100000' -or $script -notmatch '0x05480000') {
    throw 'mkimage.sh must enforce the RK3588 Linux AMP kernel addresses.'
}
if ($defaultIts -notmatch 'linux\s*\{[\s\S]*?cpu\s*=\s*<0x000>[\s\S]*?load\s*=\s*<0x02100000>[\s\S]*?load_c\s*=\s*<0x05480000>') {
    throw 'amp_linux.its must retain the CPU0 Linux coordination node and both load addresses.'
}

Write-Output 'RTPA single-payload AMP static tests passed.'
