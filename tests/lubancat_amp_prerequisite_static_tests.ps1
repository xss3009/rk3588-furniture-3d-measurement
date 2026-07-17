$ErrorActionPreference = 'Stop'

$scripts = @(
    (Join-Path $PSScriptRoot '..\firmware_rtthread_amp\tests\lubancat_amp_static_tests.ps1'),
    (Join-Path $PSScriptRoot '..\sdk_overlay\rtos\bsp\rockchip\rk3588-64\tests\lubancat_amp_static_tests.ps1')
)
$tempRoot = Join-Path ([IO.Path]::GetTempPath()) ('lubancat_amp_prereq_' + [Guid]::NewGuid().ToString('N'))

function New-FixtureFile {
    param([Parameter(Mandatory = $true)][string]$RelativePath)

    $path = Join-Path $tempRoot $RelativePath
    New-Item -ItemType Directory -Path (Split-Path -Parent $path) -Force | Out-Null
    Set-Content -LiteralPath $path -Value 'fixture' -Encoding Ascii
}

$fixturePaths = @(
    'build.sh',
    'kernel-6.1\Makefile',
    'u-boot\Makefile',
    'rtos\Kconfig',
    'kernel-6.1\arch\arm64\boot\dts\rockchip\rk3588-lubancat-5.dts',
    'kernel-6.1\arch\arm64\boot\dts\rockchip\rk3588-lubancat-5-linux-amp.dts',
    'kernel-6.1\arch\arm64\boot\dts\rockchip\rk3588-lubancat-5io-linux-amp.dts',
    'kernel-6.1\arch\arm64\boot\dts\rockchip\Makefile',
    'device\rockchip\.chips\rk3588\parameter-amp.txt',
    'ubuntu22.04\ubuntu-rk3588-xfce-rootfs.img',
    'device\rockchip\.chips\rk3588\amp_linux.its',
    'rtos\bsp\rockchip\rk3588-64\build.sh',
    'rtos\bsp\rockchip\rk3588-64\rtconfig.py',
    'rtos\tools\genversion.py',
    'u-boot\lib\sysmem.c',
    'u-boot\drivers\cpu\rockchip_amp.c',
    'ubuntu22.04\overlay\etc\init.d\boot_init.sh',
    'ubuntu22.04\binary\etc\init.d\boot_init.sh',
    'kernel-6.1\extboot\uEnv\uEnvLubanCat5AMP.txt',
    'kernel-6.1\extboot\uEnv\uEnvLubanCat5IOAMP.txt',
    'ubuntu22.04\binary\boot\uEnv\uEnvLubanCat5AMP.txt',
    'ubuntu22.04\binary\boot\uEnv\uEnvLubanCat5IOAMP.txt'
)

$savedSdkRoot = $env:RTPA_SDK_ROOT
$savedRtosRoot = $env:RTPA_RTOS_ROOT
try {
    foreach ($path in $fixturePaths) {
        New-FixtureFile -RelativePath $path
    }
    $env:RTPA_SDK_ROOT = $tempRoot
    $env:RTPA_RTOS_ROOT = $null

    foreach ($scriptPath in $scripts) {
        $ErrorActionPreference = 'Continue'
        $output = @(& powershell.exe -NoProfile -ExecutionPolicy Bypass -File $scriptPath 2>&1)
        $exitCode = $LASTEXITCODE
        $ErrorActionPreference = 'Stop'
        if ($exitCode -eq 0) {
            throw "A recognized full SDK with a missing tested defconfig must fail: $scriptPath Output=$($output -join ' | ')"
        }
        if ($output -match '^SKIP:') {
            throw "A recognized full SDK must not skip a missing tested defconfig: $scriptPath"
        }
        if (($output -join "`n") -notmatch 'LubanCat RK3588 AMP defconfig is missing') {
            throw "The missing tested defconfig must be reported explicitly: $scriptPath Output=$($output -join ' | ')"
        }
    }
}
finally {
    $env:RTPA_SDK_ROOT = $savedSdkRoot
    $env:RTPA_RTOS_ROOT = $savedRtosRoot
    if (Test-Path -LiteralPath $tempRoot) {
        Remove-Item -LiteralPath $tempRoot -Recurse -Force
    }
}

Write-Host 'LubanCat AMP prerequisite static tests passed.'
