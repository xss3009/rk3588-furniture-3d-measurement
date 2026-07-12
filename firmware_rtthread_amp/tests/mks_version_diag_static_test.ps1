$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent $PSScriptRoot
$applications = Join-Path $bspRoot 'applications'
$driverPath = Join-Path $applications 'rtpa_mks_servo_can.c'
$headerPath = Join-Path $applications 'rtpa_mks_servo_can.h'
$stepperPath = Join-Path $applications 'rtpa_stepper.c'

$driver = Get-Content -LiteralPath $driverPath -Raw
$header = Get-Content -LiteralPath $headerPath -Raw
$stepper = Get-Content -LiteralPath $stepperPath -Raw

function Require-Text($Text, $Pattern, $Message) {
    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

$knownVersionFrame = @(0x40, 0x14, 0x01, 0x00, 0x09, 0x20, 0x80)
$knownVersionChecksum = (0x02 + ($knownVersionFrame[0..5] | Measure-Object -Sum).Sum) -band 0xFF
if ($knownVersionChecksum -ne $knownVersionFrame[6]) {
    throw 'The captured V1.0.9 response 40 14 01 00 09 20 80 must pass the documented ID-plus-payload checksum.'
}

Require-Text $driver 'RTPA_MKS_CMD_READ_VERSION\s+0x40U' `
    'The MKS driver must define the official read-version command 0x40.'
Require-Text $header 'rtpa_mks_servo_can_read_version' `
    'The MKS driver header must expose a read-version API.'
Require-Text $driver 'rtpa_mks_servo_can_read_version' `
    'The MKS driver must implement the read-version API.'
Require-Text $header 'rt_uint32_t\s+\*firmware_version' `
    'The V1.0.9 firmware version has three bytes and must not be truncated to uint16.'
Require-Text $driver 'rxmsg\.len\s*!=\s*7U' `
    'The read-version API must accept the captured seven-byte V1.0.9 response exactly.'
Require-Text $driver `
    'rxmsg\.data\[2\]\s*<<\s*16[\s\S]*rxmsg\.data\[3\]\s*<<\s*8[\s\S]*rxmsg\.data\[4\]' `
    'The read-version API must retain all three firmVer bytes (for example 01 00 09).'
Require-Text $stepper 'rt_uint32_t\s+firmware_version' `
    'The MSH diagnostic must retain the full 24-bit firmware version.'
Require-Text $stepper `
    'firmware=%u\.%u\.%u[\s\S]*firmware_version\s*>>\s*16[\s\S]*firmware_version\s*>>\s*8[\s\S]*firmware_version' `
    'The MSH diagnostic must print the firmware version as major.minor.patch.'
Require-Text $stepper 'MSH_CMD_EXPORT\(mks_version1,' `
    'The RT-Thread shell must expose the non-moving mks_version1 diagnostic.'

Write-Host 'MKS version diagnostic static test passed.'
