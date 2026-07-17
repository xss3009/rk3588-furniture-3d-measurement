$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$sdkRoot = Resolve-RtpaSdkRoot -StartPath $PSScriptRoot -RequiredPath @(
    'device\rockchip\.chips\rk3588\amp_linux.its',
    'device\rockchip\common\scripts\mk-amp.sh'
)
$itsPath = Join-Path $sdkRoot 'device\rockchip\.chips\rk3588\amp_linux.its'
$hookPath = Join-Path $sdkRoot 'device\rockchip\common\scripts\mk-amp.sh'

$its = Get-Content $itsPath -Raw
$hook = Get-Content $hookPath -Raw

$amp3 = [regex]::Match(
    $its,
    'amp3\s*\{(?<body>[\s\S]*?)^\s*\};',
    [System.Text.RegularExpressions.RegexOptions]::Multiline
)
if (-not $amp3.Success) {
    throw 'RK3588 AMP ITS is missing the amp3 image node.'
}

$amp3Body = $amp3.Groups['body'].Value
if ($amp3Body -notmatch 'cpu\s*=\s*<0x300>') {
    throw 'RK3588 amp3 must target A55 core3 (CPU 0x300).'
}
if ($amp3Body -notmatch 'load\s*=\s*<0x01800000>') {
    throw 'RK3588 amp3 must load at the reserved RT address 0x01800000.'
}
if ($its -notmatch 'linux\s*\{[\s\S]*?load\s*=\s*<0x02100000>') {
    throw 'RK3588 Linux FIT load address must remain 0x02100000.'
}
if ($hook -notmatch 'rk3588-64 amp3 must run on cpu3 at 0x01800000') {
    throw 'The top-level AMP build must reject an unsafe RK3588 RT load address.'
}

Write-Host 'RK3588 AMP layout static tests passed.'
