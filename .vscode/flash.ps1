# 用 openocd 把 build/ 下最新的 .elf 烧进 STM32H723VGT6
# 用法：VSCode 里 终端 → 运行任务 → "⚡ Flash Only (Download)"
#       或  powershell -ExecutionPolicy Bypass -File .vscode\flash.ps1 [-Probe cmsis-dap|stlink]
#
# 探针：默认自动识别 —— 插着 ST-Link 就用 stlink.cfg，否则用 cmsis-dap.cfg。
#       Horco/无限 CMSIS-DAP、DAPLink 之类都走 cmsis-dap；两者协议不同，
#       选错会报 "Error: open failed"。

param(
    [ValidateSet('auto', 'cmsis-dap', 'stlink')]
    [string]$Probe = 'auto'
)

if ($Probe -eq 'auto') {
    $stlink = $null
    try {
        $stlink = Get-PnpDevice -PresentOnly -ErrorAction Stop |
                  Where-Object { $_.FriendlyName -match 'ST-?Link' }
    } catch {
        $stlink = $null
    }
    $Probe = if ($stlink) { 'stlink' } else { 'cmsis-dap' }
}

$ifCfg = if ($Probe -eq 'stlink') { 'interface/stlink.cfg' } else { 'interface/cmsis-dap.cfg' }
Write-Host "Probe: $Probe  ($ifCfg)"

# 优先烧 Debug，没有就烧 build/ 下最新的 .elf
$elf = Get-ChildItem -Path "$PSScriptRoot/../build/Debug" -Filter *.elf -ErrorAction SilentlyContinue |
       Select-Object -First 1

if (-not $elf) {
    $elf = Get-ChildItem -Path "$PSScriptRoot/../build" -Filter *.elf -Recurse -ErrorAction SilentlyContinue |
           Sort-Object LastWriteTime -Descending |
           Select-Object -First 1
}

if (-not $elf) {
    Write-Error "没找到 .elf，先编译：cmake --build build/Debug"
    exit 1
}

$elfPath = $elf.FullName -replace '\\', '/'
Write-Host "Flashing: $elfPath"

$openocdArgs = @(
    '-f', $ifCfg,
    '-f', 'target/stm32h7x.cfg',
    '-c', 'init',
    '-c', 'reset init',
    '-c', "program $elfPath verify",
    '-c', 'reset halt',
    '-c', 'resume',
    '-c', 'shutdown'
)

& openocd @openocdArgs
exit $LASTEXITCODE
