$ErrorActionPreference = 'Stop'

$bspRoot = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$toolsDir = Join-Path $bspRoot 'tools'
$docsDir = Join-Path $bspRoot 'docs'
if (-not (Test-Path $toolsDir)) {
    $toolsDir = Join-Path $bspRoot 'linux_tools'
}
if (-not (Test-Path $docsDir)) {
    $docsDir = Join-Path $bspRoot 'docs'
}
$daemonPath = Join-Path $toolsDir 'rtpa_motor_daemon.c'
$clientPath = Join-Path $toolsDir 'rtpa_motor_daemon_client.py'
$unitPath = Join-Path $toolsDir 'systemd/rtpa-motor-daemon.service'
$envPath = Join-Path $toolsDir 'systemd/rtpa-motor-daemon.env'
$installPath = Join-Path $toolsDir 'install_rtpa_motor_daemon_service.sh'
$mkPath = Join-Path $toolsDir 'Makefile'
$docPath = Join-Path $docsDir 'rtpa_mks_can_linux_interface_zh.md'

function Read-Required {
    param(
        [string]$Path,
        [string]$Description
    )

    if (-not (Test-Path $Path)) {
        throw "Missing $Description`: $Path"
    }

    return Get-Content $Path -Raw
}

function Assert-Contains {
    param(
        [string]$Text,
        [string]$Pattern,
        [string]$Message
    )

    if ($Text -notmatch $Pattern) {
        throw $Message
    }
}

function Assert-NotContains {
    param(
        [string]$Text,
        [string]$Pattern,
        [string]$Message
    )

    if ($Text -match $Pattern) {
        throw $Message
    }
}

$daemon = Read-Required $daemonPath 'RTPA motor daemon source'
$client = Read-Required $clientPath 'RTPA motor daemon client'
$unit = Read-Required $unitPath 'RTPA motor daemon systemd unit'
$env = Read-Required $envPath 'RTPA motor daemon environment file'
$install = Read-Required $installPath 'RTPA motor daemon install script'
$mk = Read-Required $mkPath 'Linux RTPA motor tools Makefile'
$doc = Read-Required $docPath 'Linux interface documentation'

Assert-Contains $daemon 'RTPA_MOTOR_DAEMON_DEFAULT_SOCKET "/run/rtpa-motor\.sock"' 'Daemon must default to /run/rtpa-motor.sock.'
Assert-Contains $daemon 'calibration_json_path' 'Daemon config must carry a calibration JSON path.'
Assert-Contains $daemon '--calibration-json' 'Daemon must accept --calibration-json for calibrated high-precision moves.'
Assert-Contains $daemon 'RTPA_MOTOR_DAEMON_CALIBRATION_JSON' 'Daemon must support the calibration JSON environment variable.'
Assert-Contains $daemon 'rtpa_motor_load_calibration_json' 'Daemon must load calibration JSON through the C API.'
Assert-Contains $daemon 'SOCK_STREAM' 'Daemon must use a local stream socket.'
Assert-Contains $daemon 'AF_UNIX' 'Daemon must use AF_UNIX, not a network socket.'
Assert-NotContains $daemon 'AF_INET' 'Daemon must not expose a TCP/IP control endpoint.'
Assert-NotContains $daemon 'SOCK_DGRAM' 'Daemon must not use datagrams for command/response control.'
Assert-Contains $daemon 'chmod\(cfg->socket_path, 0660\)' 'Daemon socket must not be world writable.'
Assert-Contains $daemon 'umask\(0007\)' 'Daemon must avoid world-accessible socket creation.'
Assert-Contains $daemon 'parse_int32_range' 'Daemon must validate signed command ranges.'
Assert-Contains $daemon 'parse_u32_range' 'Daemon must validate unsigned command ranges.'
Assert-Contains $daemon 'MAX_ABS_TURNTABLE_MDEG' 'Daemon must enforce a turntable movement limit.'
Assert-Contains $daemon 'MAX_ABS_LINEAR_UM' 'Daemon must enforce a linear movement limit.'
Assert-Contains $daemon 'MAX_RPM' 'Daemon must enforce an RPM limit.'
Assert-Contains $daemon 'json_escape_string' 'Daemon must JSON-escape error text.'
Assert-Contains $daemon 'rtpa_motor_get_status' 'Daemon must expose status through the C API.'
Assert-Contains $daemon 'rtpa_motor_stop' 'Daemon must call the stop API.'
Assert-Contains $daemon 'MOTOR_ALL' 'Daemon must support stop all.'
Assert-Contains $daemon 'rtpa_motor_move_rel_angle_mdeg' 'Daemon must support turntable relative movement in mdeg.'
Assert-Contains $daemon 'rtpa_motor_move_rel_linear_um' 'Daemon must support linear relative movement in um.'
Assert-Contains $daemon 'rtpa_motor_set_can_bitrate' 'Daemon must set the configured CAN bitrate through the C API.'
Assert-NotContains $daemon 'rk_can1' 'Daemon must not directly operate the RT-owned CAN peripheral.'
Assert-NotContains $daemon '/dev/can' 'Daemon must not access Linux CAN devices directly.'

Assert-Contains $client '/run/rtpa-motor\.sock' 'Client must default to the daemon socket path.'
Assert-Contains $client 'status' 'Client must support status.'
Assert-Contains $client 'move-rel-turntable' 'Client must support turntable movement.'
Assert-Contains $client 'move-rel-linear' 'Client must support linear movement.'
Assert-Contains $client 'stop-all' 'Client must support stop-all.'
Assert-Contains $client 'json\.loads' 'Client must parse JSON responses.'

Assert-Contains $unit 'ExecStart=/usr/local/bin/rtpa_motor_daemon' 'Service must run the installed daemon binary.'
Assert-Contains $unit 'EnvironmentFile=-/etc/default/rtpa-motor-daemon' 'Service must load editable daemon config.'
Assert-Contains $unit 'RTPA_MOTOR_DAEMON_CALIBRATION_JSON' 'Service must pass calibration JSON config to the daemon.'
Assert-Contains $unit 'Restart=on-failure' 'Service must restart after daemon failure.'
Assert-Contains $unit 'User=root' 'Service must run with root only because /dev/mem access is centralized here.'
Assert-Contains $unit 'UMask=0007' 'Service must keep the socket group-writable but not world-writable.'
Assert-NotContains $unit 'rk_can1' 'Service must not claim RT-owned CAN.'
Assert-NotContains $unit 'uart3' 'Service must not claim the RT debug UART.'

Assert-Contains $env 'RTPA_MOTOR_DAEMON_SOCKET="/run/rtpa-motor\.sock"' 'Environment file must expose the socket path.'
Assert-Contains $env 'RTPA_MOTOR_DAEMON_CAN_BITRATE="500000"' 'Environment file must default CAN to 500 kbit/s.'
Assert-Contains $env 'RTPA_MOTOR_DAEMON_TIMEOUT_MS="30000"' 'Environment file must set an explicit command timeout.'
Assert-Contains $env 'RTPA_MOTOR_DAEMON_CALIBRATION_JSON=""' 'Environment file must expose optional calibration JSON config.'

Assert-Contains $install 'install -m 0755 rtpa_motor_daemon /usr/local/bin/rtpa_motor_daemon' 'Install script must install the daemon.'
Assert-Contains $install 'install -m 0755 rtpa_motor_daemon_client.py /usr/local/bin/rtpa_motor_daemon_client' 'Install script must install the client.'
Assert-Contains $install 'systemctl enable rtpa-motor-daemon.service' 'Install script must enable the daemon service.'
Assert-Contains $install '--no-start' 'Install script must support no-start installs.'

Assert-Contains $mk 'RTPA_DAEMON := rtpa_motor_daemon' 'Makefile must declare the daemon target.'
Assert-Contains $mk 'rtpa_motor_daemon_client\.py' 'Makefile must track the daemon client.'
Assert-Contains $mk 'install_rtpa_motor_daemon_service\.sh' 'Makefile must make the daemon installer executable.'
Assert-Contains $mk 'rtpa-motor-daemon\.service' 'Makefile must mention the daemon systemd unit.'

Assert-Contains $doc 'rtpa_motor_daemon' 'Linux interface doc must describe the daemon.'
Assert-Contains $doc '/run/rtpa-motor\.sock' 'Linux interface doc must document the daemon socket.'
Assert-Contains $doc 'rtpa_motor_daemon_client' 'Linux interface doc must document the daemon client.'
Assert-Contains $doc 'Qt-UI-no-root' 'Linux interface doc must state the Qt UI should not need root when using the daemon.'
Assert-Contains $doc '--calibration-json' 'Linux interface doc must document daemon calibration JSON loading.'

Write-Host 'RK3588 RTPA motor daemon static tests passed.'
