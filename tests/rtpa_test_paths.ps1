function Get-RtpaTestStartDirectory {
    param([Parameter(Mandatory = $true)][string]$StartPath)

    $fullPath = [IO.Path]::GetFullPath($StartPath)
    if (Test-Path -LiteralPath $fullPath -PathType Leaf) {
        return Split-Path -Parent $fullPath
    }
    return $fullPath
}

function Test-RtpaRequiredPaths {
    param(
        [Parameter(Mandatory = $true)][string]$Root,
        [Parameter(Mandatory = $true)][AllowEmptyCollection()][string[]]$RequiredPath
    )

    if (-not (Test-Path -LiteralPath $Root -PathType Container)) {
        return $false
    }
    foreach ($relativePath in $RequiredPath) {
        if (-not (Test-Path -LiteralPath (Join-Path $Root $relativePath) -PathType Leaf)) {
            return $false
        }
    }
    return $true
}

function Resolve-RtpaRepositoryRoot {
    param(
        [string]$StartPath = $PSScriptRoot,
        [string[]]$RequiredPath = @(
            'firmware_rtthread_amp\applications\rtpa_stepper.c',
            'linux_dashboard\dashboard_server.py'
        )
    )

    $cursor = Get-RtpaTestStartDirectory -StartPath $StartPath
    while (-not [string]::IsNullOrWhiteSpace($cursor)) {
        if (Test-RtpaRequiredPaths -Root $cursor -RequiredPath $RequiredPath) {
            return (Resolve-Path -LiteralPath $cursor).Path
        }
        $parent = Split-Path -Parent $cursor
        if ($parent -eq $cursor) {
            break
        }
        $cursor = $parent
    }

    throw "Cannot locate an RTPA repository root containing: $($RequiredPath -join ', '). Searched from $(Get-RtpaTestStartDirectory -StartPath $StartPath)"
}

function Find-RtpaContainingBspPackageRoot {
    param([Parameter(Mandatory = $true)][string]$StartDirectory)

    $cursor = [IO.Path]::GetFullPath($StartDirectory)
    while (-not [string]::IsNullOrWhiteSpace($cursor)) {
        $leaf = Split-Path -Leaf $cursor
        if ($leaf -eq 'firmware_rtthread_amp' -or $leaf -eq 'rk3588-64') {
            return $cursor
        }
        $parent = Split-Path -Parent $cursor
        if ($parent -eq $cursor) {
            break
        }
        $cursor = $parent
    }
    return $null
}

function Resolve-RtpaBspRoot {
    param(
        [string]$StartPath = $PSScriptRoot,
        [string[]]$RequiredPath = @('applications\rtpa_abi.h', 'applications\rtpa_stepper.c')
    )

    $startDirectory = Get-RtpaTestStartDirectory -StartPath $StartPath
    $packageRoot = Find-RtpaContainingBspPackageRoot -StartDirectory $startDirectory
    if ($null -ne $packageRoot) {
        if (Test-RtpaRequiredPaths -Root $packageRoot -RequiredPath $RequiredPath) {
            return (Resolve-Path -LiteralPath $packageRoot).Path
        }
        $missingPaths = @(
            $RequiredPath | Where-Object {
                -not (Test-Path -LiteralPath (Join-Path $packageRoot $_) -PathType Leaf)
            }
        )
        throw "RTPA package root $packageRoot is missing required path(s): $($missingPaths -join ', ')"
    }

    $candidates = [Collections.Generic.List[string]]::new()
    $addCandidate = {
        param([string]$Path)
        if ([string]::IsNullOrWhiteSpace($Path)) {
            return
        }
        $fullPath = [IO.Path]::GetFullPath($Path)
        if (-not $candidates.Contains($fullPath)) {
            $candidates.Add($fullPath)
        }
    }

    & $addCandidate (Split-Path -Parent $startDirectory)
    $cursor = $startDirectory
    while (-not [string]::IsNullOrWhiteSpace($cursor)) {
        if ((Split-Path -Leaf $cursor) -eq 'rk3588-64') {
            & $addCandidate $cursor
        }
        & $addCandidate (Join-Path $cursor 'firmware_rtthread_amp')
        & $addCandidate (Join-Path $cursor 'bsp\rockchip\rk3588-64')
        & $addCandidate (Join-Path $cursor 'rtos\bsp\rockchip\rk3588-64')
        & $addCandidate (Join-Path $cursor 'sdk_overlay\rtos\bsp\rockchip\rk3588-64')
        $parent = Split-Path -Parent $cursor
        if ($parent -eq $cursor) {
            break
        }
        $cursor = $parent
    }

    if (-not [string]::IsNullOrWhiteSpace($env:RTPA_RTOS_ROOT)) {
        & $addCandidate (Join-Path $env:RTPA_RTOS_ROOT 'bsp\rockchip\rk3588-64')
    }
    if (-not [string]::IsNullOrWhiteSpace($env:RTPA_SDK_ROOT)) {
        & $addCandidate (Join-Path $env:RTPA_SDK_ROOT 'rtos\bsp\rockchip\rk3588-64')
    }

    foreach ($candidate in $candidates) {
        if (Test-RtpaRequiredPaths -Root $candidate -RequiredPath $RequiredPath) {
            return (Resolve-Path -LiteralPath $candidate).Path
        }
    }

    throw "Cannot locate an RK3588 RTPA BSP containing: $($RequiredPath -join ', '). Searched from $startDirectory"
}

function Resolve-RtpaSdkRoot {
    param(
        [string]$StartPath = $PSScriptRoot,
        [string[]]$RequiredPath = @('device\rockchip\common\scripts\mk-amp.sh'),
        [switch]$AllowMissing
    )

    $startDirectory = Get-RtpaTestStartDirectory -StartPath $StartPath
    $candidates = [Collections.Generic.List[string]]::new()
    $addCandidate = {
        param([string]$Path)
        if ([string]::IsNullOrWhiteSpace($Path)) {
            return
        }
        $fullPath = [IO.Path]::GetFullPath($Path)
        if (-not $candidates.Contains($fullPath)) {
            $candidates.Add($fullPath)
        }
    }

    $cursor = $startDirectory
    while (-not [string]::IsNullOrWhiteSpace($cursor)) {
        & $addCandidate (Join-Path $cursor 'sdk_overlay')
        & $addCandidate $cursor
        $parent = Split-Path -Parent $cursor
        if ($parent -eq $cursor) {
            break
        }
        $cursor = $parent
    }

    if (-not [string]::IsNullOrWhiteSpace($env:RTPA_SDK_ROOT)) {
        & $addCandidate $env:RTPA_SDK_ROOT
    }
    if (-not [string]::IsNullOrWhiteSpace($env:RTPA_RTOS_ROOT)) {
        & $addCandidate (Split-Path -Parent ([IO.Path]::GetFullPath($env:RTPA_RTOS_ROOT)))
    }

    foreach ($candidate in $candidates) {
        if (Test-RtpaRequiredPaths -Root $candidate -RequiredPath $RequiredPath) {
            return (Resolve-Path -LiteralPath $candidate).Path
        }
    }

    if ($AllowMissing) {
        return $null
    }
    throw "Cannot locate an SDK root containing: $($RequiredPath -join ', '). Searched from $startDirectory"
}

function Resolve-RtpaRtosRoot {
    param(
        [string]$StartPath = $PSScriptRoot,
        [string[]]$RequiredPath = @('bsp\rockchip\rk3588-64\applications\rtpa_abi.h'),
        [switch]$AllowMissing
    )

    $startDirectory = Get-RtpaTestStartDirectory -StartPath $StartPath
    $candidates = [Collections.Generic.List[string]]::new()
    $addCandidate = {
        param([string]$Path)
        if ([string]::IsNullOrWhiteSpace($Path)) {
            return
        }
        $fullPath = [IO.Path]::GetFullPath($Path)
        if (-not $candidates.Contains($fullPath)) {
            $candidates.Add($fullPath)
        }
    }

    $cursor = $startDirectory
    while (-not [string]::IsNullOrWhiteSpace($cursor)) {
        if ((Split-Path -Leaf $cursor) -eq 'rtos') {
            & $addCandidate $cursor
        }
        & $addCandidate (Join-Path $cursor 'rtos')
        & $addCandidate (Join-Path $cursor 'sdk_overlay\rtos')
        $parent = Split-Path -Parent $cursor
        if ($parent -eq $cursor) {
            break
        }
        $cursor = $parent
    }

    if (-not [string]::IsNullOrWhiteSpace($env:RTPA_RTOS_ROOT)) {
        & $addCandidate $env:RTPA_RTOS_ROOT
    }
    if (-not [string]::IsNullOrWhiteSpace($env:RTPA_SDK_ROOT)) {
        & $addCandidate (Join-Path $env:RTPA_SDK_ROOT 'rtos')
    }

    foreach ($candidate in $candidates) {
        if (Test-RtpaRequiredPaths -Root $candidate -RequiredPath $RequiredPath) {
            return (Resolve-Path -LiteralPath $candidate).Path
        }
    }

    if ($AllowMissing) {
        return $null
    }
    throw "Cannot locate an RTOS root containing: $($RequiredPath -join ', '). Searched from $startDirectory"
}
