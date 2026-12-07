# Fallback when /mnt/win is not mounted: push this repo to Ubuntu VM.
# Usage (PowerShell):
#   .\tools\push_to_vm.ps1 -VmHost 192.168.101.77

param(
    [string]$VmHost = "192.168.101.77",
    [string]$VmUser = "htnice",
    [string]$RemoteDir = "work/GT6606-xunhuan-src"
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$Vm = "$VmUser@$VmHost"

Write-Host "==> mkdir on VM"
ssh $Vm "mkdir -p ~/$RemoteDir"

Write-Host "==> scp project -> ${Vm}:${RemoteDir}"
# Avoid trailing slash / ~/ which break Windows OpenSSH scp
scp -r `
    "$Root\Makefile" `
    "$Root\Source" `
    "$Root\main" `
    "$Root\Include" `
    "$Root\lib" `
    "$Root\obj" `
    "$Root\Config" `
    "$Root\build_xunhuan_arm.sh" `
    "$Root\deploy_xunhuan.sh" `
    "$Root\mount_win.sh" `
    "${Vm}:${RemoteDir}/"

Write-Host "OK. On VM you can either:"
Write-Host "  1) mount /mnt/win then: bash /mnt/win/Github/GT6606-xunhuan/build_xunhuan_arm.sh"
Write-Host "  2) or temp build from copy: SRC=`$HOME/$RemoteDir bash `$HOME/$RemoteDir/build_xunhuan_arm.sh"
