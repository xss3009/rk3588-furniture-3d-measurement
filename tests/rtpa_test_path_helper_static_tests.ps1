$ErrorActionPreference = 'Stop'

$helperPaths = @(
    (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1'),
    (Join-Path $PSScriptRoot '..\firmware_rtthread_amp\tests\rtpa_test_paths.ps1'),
    (Join-Path $PSScriptRoot '..\sdk_overlay\rtos\bsp\rockchip\rk3588-64\tests\rtpa_test_paths.ps1')
)

foreach ($helperPath in $helperPaths) {
    if (-not (Test-Path -LiteralPath $helperPath -PathType Leaf)) {
        throw "RTPA test path helper is missing: $helperPath"
    }
}

$tempRoot = Join-Path ([IO.Path]::GetTempPath()) ('rtpa_test_paths_' + [Guid]::NewGuid().ToString('N'))

function New-File {
    param([Parameter(Mandatory = $true)][string]$Path)

    $parent = Split-Path -Parent $Path
    New-Item -ItemType Directory -Path $parent -Force | Out-Null
    Set-Content -LiteralPath $Path -Value 'fixture' -Encoding Ascii
}

function Assert-PathEqual {
    param(
        [Parameter(Mandatory = $true)][string]$Actual,
        [Parameter(Mandatory = $true)][string]$Expected,
        [Parameter(Mandatory = $true)][string]$Message
    )

    $actualFull = [IO.Path]::GetFullPath($Actual).TrimEnd('\', '/')
    $expectedFull = [IO.Path]::GetFullPath($Expected).TrimEnd('\', '/')
    if ($actualFull -ne $expectedFull) {
        throw "$Message Expected=$expectedFull Actual=$actualFull"
    }
}

function Assert-ThrowsMatching {
    param(
        [Parameter(Mandatory = $true)][scriptblock]$Action,
        [Parameter(Mandatory = $true)][string]$Pattern,
        [Parameter(Mandatory = $true)][string]$Message
    )

    try {
        & $Action
    }
    catch {
        if ($_.Exception.Message -notmatch $Pattern) {
            throw "$Message UnexpectedError=$($_.Exception.Message)"
        }
        return
    }
    throw "$Message Expected an exception matching: $Pattern"
}

try {
    $packageRoot = Join-Path $tempRoot 'repo\firmware_rtthread_amp'
    $packageTests = Join-Path $packageRoot 'tests'
    New-File (Join-Path $packageRoot 'applications\rtpa_abi.h')
    New-File (Join-Path $packageRoot 'applications\rtpa_stepper.c')
    New-File (Join-Path $tempRoot 'repo\linux_dashboard\dashboard_server.py')
    New-File (Join-Path $tempRoot 'repo\rtos\bsp\rockchip\rk3588-64\applications\rtpa_abi.h')
    New-File (Join-Path $tempRoot 'repo\rtos\bsp\rockchip\rk3588-64\applications\rtpa_stepper.c')

    $rootTests = Join-Path $tempRoot 'repo\tests'
    New-Item -ItemType Directory -Path $rootTests -Force | Out-Null

    $fullSdkRoot = Join-Path $tempRoot 'full_sdk'
    $fullSdkTests = Join-Path $fullSdkRoot 'rtos\bsp\rockchip\rk3588-64\tests'
    New-File (Join-Path $fullSdkRoot 'rtos\bsp\rockchip\rk3588-64\applications\rtpa_abi.h')
    New-File (Join-Path $fullSdkRoot 'rtos\bsp\rockchip\rk3588-64\applications\rtpa_stepper.c')
    New-File (Join-Path $fullSdkRoot 'device\rockchip\.chips\rk3588\amp_linux.its')

    $overlayRoot = Join-Path $tempRoot 'repo\sdk_overlay'
    New-File (Join-Path $overlayRoot 'device\rockchip\.chips\rk3588\amp_linux.its')
    New-File (Join-Path $overlayRoot 'rtos\bsp\rockchip\common\hal\rk3588.h')
    New-File (Join-Path $fullSdkRoot 'rtos\bsp\rockchip\common\hal\rk3588.h')

    $lockedFirmwareRoot = Join-Path $tempRoot 'locked_firmware\repo\firmware_rtthread_amp'
    $lockedFirmwareTests = Join-Path $lockedFirmwareRoot 'tests'
    New-File (Join-Path $lockedFirmwareRoot 'applications\rtpa_stepper.c')
    New-File (Join-Path $tempRoot 'locked_firmware\repo\sdk_overlay\rtos\bsp\rockchip\rk3588-64\applications\rtpa_abi.h')
    New-File (Join-Path $tempRoot 'locked_firmware\repo\sdk_overlay\rtos\bsp\rockchip\rk3588-64\applications\rtpa_stepper.c')

    $lockedOverlayRoot = Join-Path $tempRoot 'locked_overlay\repo\sdk_overlay\rtos\bsp\rockchip\rk3588-64'
    $lockedOverlayTests = Join-Path $lockedOverlayRoot 'tests'
    New-File (Join-Path $lockedOverlayRoot 'applications\rtpa_stepper.c')
    New-File (Join-Path $tempRoot 'locked_overlay\repo\firmware_rtthread_amp\applications\rtpa_abi.h')
    New-File (Join-Path $tempRoot 'locked_overlay\repo\firmware_rtthread_amp\applications\rtpa_stepper.c')

    foreach ($helperPath in $helperPaths) {
        . $helperPath

        Assert-PathEqual `
            (Resolve-RtpaBspRoot -StartPath $packageTests) `
            $packageRoot `
            'The current package BSP must win over an ancestor full-SDK candidate.'
        Assert-PathEqual `
            (Resolve-RtpaRepositoryRoot -StartPath $packageTests) `
            (Join-Path $tempRoot 'repo') `
            'Firmware package tests must resolve the submission repository root.'
        Assert-PathEqual `
            (Resolve-RtpaRepositoryRoot -StartPath (Join-Path $tempRoot 'repo\sdk_overlay\rtos\bsp\rockchip\rk3588-64\tests')) `
            (Join-Path $tempRoot 'repo') `
            'Overlay tests must resolve the same submission repository root.'
        Assert-PathEqual `
            (Resolve-RtpaBspRoot -StartPath $rootTests) `
            $packageRoot `
            'Root tests must resolve the packaged firmware BSP.'
        Assert-PathEqual `
            (Resolve-RtpaBspRoot -StartPath $fullSdkTests) `
            (Join-Path $fullSdkRoot 'rtos\bsp\rockchip\rk3588-64') `
            'An overlay copied into a full SDK must resolve its containing BSP.'
        Assert-ThrowsMatching `
            { Resolve-RtpaBspRoot -StartPath $lockedFirmwareTests } `
            'firmware_rtthread_amp.*rtpa_abi\.h' `
            'A firmware package missing a required core file must not fall back to sdk_overlay.'
        Assert-ThrowsMatching `
            { Resolve-RtpaBspRoot -StartPath $lockedOverlayTests } `
            'rk3588-64.*rtpa_abi\.h' `
            'An rk3588-64 package missing a required core file must not fall back to firmware_rtthread_amp.'
        Assert-PathEqual `
            (Resolve-RtpaSdkRoot -StartPath $packageTests -RequiredPath 'device\rockchip\.chips\rk3588\amp_linux.its') `
            $overlayRoot `
            'The submission package must use its sdk_overlay before an external SDK.'
        Assert-PathEqual `
            (Resolve-RtpaSdkRoot -StartPath $fullSdkTests -RequiredPath 'device\rockchip\.chips\rk3588\amp_linux.its') `
            $fullSdkRoot `
            'An overlay copied into a full SDK must resolve the containing SDK.'
        Assert-PathEqual `
            (Resolve-RtpaRtosRoot -StartPath $packageTests -RequiredPath 'bsp\rockchip\common\hal\rk3588.h') `
            (Join-Path $overlayRoot 'rtos') `
            'Package tests must resolve common RTOS sources from sdk_overlay.'
        Assert-PathEqual `
            (Resolve-RtpaRtosRoot -StartPath $fullSdkTests -RequiredPath 'bsp\rockchip\common\hal\rk3588.h') `
            (Join-Path $fullSdkRoot 'rtos') `
            'An overlay copied into a full SDK must resolve the containing RTOS root.'

        $missing = Resolve-RtpaSdkRoot `
            -StartPath $packageTests `
            -RequiredPath 'kernel-6.1\arch\arm64\boot\dts\rockchip\missing.dts' `
            -AllowMissing
        if ($null -ne $missing) {
            throw "AllowMissing must return null when the full-SDK prerequisite is absent: $missing"
        }

        $emptyTests = Join-Path $tempRoot 'empty\tests'
        New-Item -ItemType Directory -Path $emptyTests -Force | Out-Null
        $emptySdk = Resolve-RtpaSdkRoot -StartPath $emptyTests -AllowMissing
        if ($null -ne $emptySdk) {
            throw "AllowMissing must not resolve a nonexistent SDK directory: $emptySdk"
        }

        $emptyRtos = Resolve-RtpaRtosRoot `
            -StartPath $emptyTests `
            -RequiredPath 'components\drivers\can\can.c' `
            -AllowMissing
        if ($null -ne $emptyRtos) {
            throw "AllowMissing must not resolve a nonexistent RTOS directory: $emptyRtos"
        }
    }
}
finally {
    if (Test-Path -LiteralPath $tempRoot) {
        Remove-Item -LiteralPath $tempRoot -Recurse -Force
    }
}

Write-Host 'RTPA test path helper static tests passed.'
