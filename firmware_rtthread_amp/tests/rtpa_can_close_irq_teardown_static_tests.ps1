$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'rtpa_test_paths.ps1')
$rtosRoot = Resolve-RtpaRtosRoot -StartPath $PSScriptRoot -RequiredPath @(
    'components\drivers\can\can.c',
    'bsp\rockchip\common\drivers\drv_canfd.c'
) -AllowMissing
if ($null -eq $rtosRoot) {
    Write-Host 'SKIP: CAN close IRQ teardown test requires a complete RTOS SDK tree.'
    return
}
$canPath = Join-Path $rtosRoot 'components\drivers\can\can.c'
$driverPath = Join-Path $rtosRoot 'bsp\rockchip\common\drivers\drv_canfd.c'
$can = Get-Content -Raw -LiteralPath $canPath
$driver = Get-Content -Raw -LiteralPath $driverPath

function Slice([string]$text, [string]$startMarker, [string]$endMarker, [string]$name) {
    $start = $text.IndexOf($startMarker)
    if ($start -lt 0) { throw "$name start marker is missing." }
    $end = $text.IndexOf($endMarker, $start + $startMarker.Length)
    if ($end -lt 0) { throw "$name end marker is missing." }
    return $text.Substring($start, $end - $start)
}

function Require([string]$text, [string]$pattern, [string]$message) {
    if ($text -notmatch $pattern) { throw $message }
}

function Require-Order([string]$text, [string[]]$markers, [string]$message) {
    $offset = 0
    foreach ($marker in $markers) {
        $index = $text.IndexOf($marker, $offset)
        if ($index -lt 0) { throw "$message Missing or out of order: $marker" }
        $offset = $index + $marker.Length
    }
}

$close = Slice $can `
    'static rt_err_t rt_can_close(struct rt_device *dev)' `
    'static rt_size_t rt_can_read' `
    'CAN close'
$control = Slice $driver `
    'static rt_err_t rockchip_canfd_control' `
    'static int rockchip_canfd_sendmsg' `
    'Rockchip CAN control'

Require $close 'struct\s+rt_can_rx_fifo\s+\*rx_fifo\s*=\s*RT_NULL\s*;' `
    'CAN close must retain the RX FIFO in a local pointer before disconnecting it.'
Require $close 'struct\s+rt_can_tx_fifo\s+\*tx_fifo\s*=\s*RT_NULL\s*;' `
    'CAN close must retain the TX FIFO in a local pointer before disconnecting it.'
Require $close 'rt_base_t\s+level\s*;' `
    'CAN close must use an interrupt critical section while disconnecting ISR-visible pointers.'

Require-Order $close @(
    'RT_DEVICE_CTRL_CLR_INT, (void *)RT_DEVICE_FLAG_INT_RX',
    'RT_DEVICE_CTRL_CLR_INT, (void *)RT_DEVICE_FLAG_INT_TX',
    'RT_DEVICE_CTRL_CLR_INT, (void *)RT_DEVICE_CAN_INT_ERR',
    'level = rt_hw_interrupt_disable()',
    'can->can_rx = RT_NULL',
    'can->can_tx = RT_NULL',
    'rt_hw_interrupt_enable(level)',
    'rt_free(rx_fifo)',
    'rt_sem_detach(&(tx_fifo->sem))',
    'rt_free(tx_fifo)'
) 'CAN close must mask all CAN IRQ sources, atomically disconnect both FIFOs, then release storage.'

$firstFree = $close.IndexOf('rt_free(')
$lastMask = $close.IndexOf('RT_DEVICE_CTRL_CLR_INT, (void *)RT_DEVICE_CAN_INT_ERR')
if (($firstFree -lt 0) -or ($lastMask -lt 0) -or ($firstFree -lt $lastMask)) {
    throw 'No CAN FIFO or header storage may be freed before all CAN interrupt sources are masked.'
}

Require-Order $control @(
    'case RT_DEVICE_CTRL_CLR_INT:',
    'rt_hw_interrupt_mask(rkcan->dev->irqNum)',
    'HAL_CANFD_GetInterrupt(rkcan->dev->pReg)',
    'HAL_GIC_ClearPending(rkcan->dev->irqNum)'
) 'Rockchip CLR_INT must mask the GIC line, clear peripheral interrupt status, and clear GIC pending state.'

Write-Host 'CAN close IRQ teardown ordering static tests passed.'
