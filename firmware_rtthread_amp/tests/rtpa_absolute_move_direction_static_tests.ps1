$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$stepperPath = Join-Path $root 'applications/rtpa_stepper.c'
$stepper = Get-Content -Raw -LiteralPath $stepperPath

function Get-Slice(
    [string]$Text,
    [string]$Start,
    [string]$End,
    [string]$Description
) {
    $startIndex = $Text.LastIndexOf($Start)
    if ($startIndex -lt 0) { throw "$Description start marker is missing." }
    $endIndex = $Text.IndexOf($End, $startIndex + $Start.Length)
    if ($endIndex -lt 0) { throw "$Description end marker is missing." }
    return $Text.Substring($startIndex, $endIndex - $startIndex)
}

function Get-DirectionViolations([string]$Source) {
    $violations = [System.Collections.Generic.List[string]]::new()
    try {
        $move = Get-Slice `
            $Source `
            'static rt_uint32_t rtpa_stepper_move_counts_locked' `
            'static rt_uint32_t rtpa_stepper_home_locked' `
            'normal move dispatch'
    }
    catch {
        $violations.Add($_.Exception.Message)
        return @($violations)
    }

    if ([regex]::Matches(
            $move,
            'position_before_counts\s*=\s*motor->actual_position_counts\s*;').Count -ne 1) {
        $violations.Add('Move dispatch must take exactly one pre-dispatch position snapshot.')
    }
    $snapshot = $move.IndexOf('position_before_counts = motor->actual_position_counts;')
    $dispatchBranch = $move.IndexOf('if ((motor_id == RTPA_STEPPER_MOTOR_LINEAR) && !dispatch_pulse_rel)')
    $moveStart = $move.IndexOf('rtpa_mks_servo_can_move_start', $dispatchBranch)
    $moveFallback = $move.IndexOf('rtpa_mks_servo_can_move(', $dispatchBranch)
    $firstPhysicalDispatch = $move.IndexOf('rtpa_mks_servo_can_move_start')
    if (($snapshot -lt 0) -or ($dispatchBranch -le $snapshot) -or
        ($firstPhysicalDispatch -le $snapshot) -or
        ($moveStart -le $dispatchBranch) -or ($moveFallback -le $moveStart)) {
        $violations.Add('The actual-position snapshot must precede every physical move dispatch branch.')
    }

    $success = $move.IndexOf('if (ret == RT_EOK)', $moveFallback)
    $targetPublish = $move.IndexOf('motor->target_position_counts = target;', $success)
    if (($success -lt 0) -or ($targetPublish -le $success)) {
        $violations.Add('Cannot isolate successful move direction publication.')
    }
    else {
        $direction = $move.Substring($success, $targetPublish - $success)
        if ($direction -notmatch 'if\s*\(absolute\)\s*\{\s*motor->direction\s*=\s*\(target\s*<\s*position_before_counts\)\s*\?\s*-1\s*:\s*1\s*;\s*\}\s*else\s*\{\s*motor->direction\s*=\s*\(counts\s*<\s*0\)\s*\?\s*-1\s*:\s*1\s*;\s*\}') {
            $violations.Add('Absolute direction must compare target with pre-dispatch actual; relative direction must use counts delta.')
        }
        if ([regex]::Matches($direction, 'motor->direction\s*=').Count -ne 2) {
            $violations.Add('Successful direction publication must have one absolute and one relative assignment.')
        }
    }

    return @($violations)
}

$violations = @(Get-DirectionViolations $stepper)
if ($violations.Count -ne 0) {
    throw ($violations -join [Environment]::NewLine)
}

$mutations = @(
    @(
        'old counts-only direction',
        'if\s*\(absolute\)\s*\{[\s\S]*?\}\s*else\s*\{[\s\S]*?motor->direction\s*=\s*\(counts\s*<\s*0\)\s*\?\s*-1\s*:\s*1\s*;\s*\}',
        'motor->direction = (counts < 0) ? -1 : 1;'
    ),
    @(
        'reversed absolute direction',
        '\(target\s*<\s*position_before_counts\)',
        '(target > position_before_counts)'
    ),
    @(
        'relative direction uses target',
        '(else\s*\{\s*motor->direction\s*=\s*)\(counts\s*<\s*0\)\s*\?\s*-1\s*:\s*1',
        '$1(target < position_before_counts) ? -1 : 1'
    ),
    @(
        'snapshot taken after dispatch',
        'position_before_counts\s*=\s*motor->actual_position_counts\s*;',
        'rtpa_mks_servo_can_move_start(&motor->cfg, dispatch_absolute, dispatch_counts, dispatch_speed_rpm, &mks_status); position_before_counts = motor->actual_position_counts;'
    )
)

foreach ($mutation in $mutations) {
    $regex = [regex]::new($mutation[1])
    if ($regex.Matches($stepper).Count -ne 1) {
        throw "Mutation fixture '$($mutation[0])' must match exactly once."
    }
    $mutant = $regex.Replace($stepper, $mutation[2], 1)
    if (@(Get-DirectionViolations $mutant).Count -eq 0) {
        throw "Static checks failed to kill mutation: $($mutation[0])"
    }
}

Write-Host 'Absolute/relative move direction static tests passed.'
