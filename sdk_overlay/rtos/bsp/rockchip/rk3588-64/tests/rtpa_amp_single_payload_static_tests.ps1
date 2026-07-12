$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$script = Get-Content -Raw -LiteralPath (Join-Path $root 'mkimage.sh')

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

Write-Output 'RTPA single-payload AMP static tests passed.'
