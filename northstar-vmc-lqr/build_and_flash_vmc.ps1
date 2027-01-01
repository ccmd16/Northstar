<#
.SYNOPSIS
  Build, host-test, and (optionally) flash Northstar Stage-1 VMC + 6-State Coupled LQR Firmware
  (northstar_vmc_lqr.bin) to DM-MC02-H7 (STM32H723VGT6).
#>
param(
    [switch]$Flash,
    [switch]$RollbackV4
)

$ErrorActionPreference = "Stop"
$FwDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$HandoffDir = Join-Path (Split-Path -Parent $FwDir) "northstar-handoff"
$StageDir = Join-Path ([IO.Path]::GetTempPath()) ("ns_vmc_lqr_" + [Guid]::NewGuid().ToString("N"))
$TmpDir = Join-Path $StageDir "tmp"
New-Item -ItemType Directory -Force -Path $TmpDir | Out-Null
$env:TEMP = $TmpDir
$env:TMP  = $TmpDir

if ($RollbackV4) {
    $OpenOcd = (Get-Command openocd -ErrorAction Stop).Source
    $OcdStage = Join-Path $StageDir "openocd"
    New-Item -ItemType Directory -Force -Path $OcdStage | Out-Null
    Copy-Item -Force (Join-Path $FwDir "flash\openocd\*") $OcdStage
    Copy-Item -Force (Join-Path $HandoffDir "recovery\v4-monitor.bin") (Join-Path $OcdStage "v4-monitor.bin")
    $Cfg = (Join-Path $OcdStage "mc02_h7_horco_swd.cfg") -replace '\\', '/'
    $Tcl = (Join-Path $OcdStage "rollback_v4_monitor.tcl") -replace '\\', '/'
    $V4Bin = (Join-Path $OcdStage "v4-monitor.bin") -replace '\\', '/'
    & $OpenOcd -f $Cfg -c "set V4_ROLLBACK_BIN {$V4Bin}" -f $Tcl
    exit $LASTEXITCODE
}

$SrcStage = Join-Path $StageDir "src_tree"
$OutStage = Join-Path $StageDir "out"
New-Item -ItemType Directory -Force -Path $SrcStage, $OutStage, $TmpDir | Out-Null
foreach ($sub in @("include", "src", "firmware", "tests")) {
    Copy-Item -Recurse -Force (Join-Path $FwDir $sub) (Join-Path $SrcStage $sub)
}

# 1. Host C11 unit & closed-loop regression tests (if gcc available)
$HostGcc = Get-Command gcc -ErrorAction SilentlyContinue
if ($HostGcc) {
    Write-Host "=== [1/3] Running C11 Host VMC+LQR Regression Suite ===" -ForegroundColor Cyan
    $env:PATH = (Split-Path -Parent $HostGcc.Source) + ";" + $env:PATH
    Push-Location $SrcStage
    try {
        $TestExe = Join-Path $OutStage "test_vmc_lqr.exe"
        & $HostGcc.Source -std=c11 -O2 -Wall -Wextra -Werror -Iinclude `
            src/core/ns_config.c src/core/ns_protocol.c src/core/ns_diag.c `
            src/core/ns_can_tx.c src/core/ns_vmc.c src/core/ns_vmc_lqr.c `
            src/core/ns_hi91.c src/core/ns_hi91_imu.c `
            src/core/ns_tf_log.c tests/test_vmc_lqr.c -lm -o $TestExe
        if ($LASTEXITCODE -ne 0) { throw "Host test compile failed!" }
        & $TestExe
        if ($LASTEXITCODE -ne 0) { throw "Host test suite FAILED!" }
        $CardTest = Join-Path $OutStage "test_tf_card.exe"
        & $HostGcc.Source -std=c11 -O2 -Wall -Wextra -Werror -Iinclude -Ifirmware `
            src/core/ns_tf_log.c firmware/mc02_tf_card.c firmware/fatfs/diskio.c `
            firmware/fatfs/ff.c firmware/fatfs/ffunicode.c tests/test_tf_card.c -o $CardTest
        if ($LASTEXITCODE -ne 0) { throw "TF test compile failed!" }
        & $CardTest
        if ($LASTEXITCODE -ne 0) { throw "TF test suite FAILED!" }
        $GmbTest = Join-Path $OutStage "test_gimbal_rs485.exe"
        & $HostGcc.Source -std=c11 -O2 -Wall -Wextra -Werror -Iinclude `
            src/core/ns_rs485_rt.c src/core/ns_gimbal_yaw.c src/core/ns_feeder.c `
            tests/test_gimbal_rs485.c -lm -o $GmbTest
        if ($LASTEXITCODE -ne 0) { throw "Gimbal RS485 host test compile failed!" }
        & $GmbTest
        if ($LASTEXITCODE -ne 0) { throw "Gimbal RS485 host test suite FAILED!" }
    } finally {
        Pop-Location
    }
}

# 2. Cross-compile STM32H723 Cortex-M7 bare-metal firmware
Write-Host "=== [2/3] Cross-compiling northstar_vmc_lqr.elf/.bin (Cortex-M7) ===" -ForegroundColor Cyan
function Resolve-ArmTool([string]$Name) {
    $cmd = Get-Command $Name -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    $candidates = @(
        "C:\Users\28111\AppData\Local\ARBATOS\toolchains\xpack-arm-none-eabi-gcc-15.2.1-1.1\bin\$Name.exe",
        "D:\ARBATOS\local\cache\zephyr-sdk\gnu\arm-zephyr-eabi\bin\$($Name -replace '^arm-none-eabi-','arm-zephyr-eabi-').exe"
    )
    foreach ($p in $candidates) {
        if (Test-Path $p) { return $p }
    }
    throw "ARM toolchain tool not found: $Name"
}
$ArmGcc     = Resolve-ArmTool "arm-none-eabi-gcc"
$ArmObjcopy = Resolve-ArmTool "arm-none-eabi-objcopy"
$ArmSize    = Resolve-ArmTool "arm-none-eabi-size"

$McuFlags = @(
    "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
    "-std=c11", "-Os", "-ffunction-sections", "-fdata-sections", "-fno-common", "-fno-math-errno",
    "-Wall", "-Wextra", "-Werror", "-Iinclude", "-Ifirmware"
)
$Sources = @(
    "src/core/ns_config.c",
    "src/core/ns_protocol.c",
    "src/core/ns_diag.c",
    "src/core/ns_can_tx.c",
    "src/core/ns_vmc.c",
    "src/core/ns_vmc_lqr.c",
    "src/core/ns_hi91.c",
    "src/core/ns_hi91_imu.c",
    "src/core/ns_tf_log.c",
    "src/core/ns_rs485_rt.c",
    "src/core/ns_gimbal_yaw.c",
    "src/core/ns_feeder.c",
    "firmware/startup_stm32h723.c",
    "firmware/mc02_bmi088_spi2.c",
    "firmware/mc02_hi91_rx.c",
    "firmware/mc02_rs485_rt.c",
    "firmware/mc02_sd_spi3.c",
    "firmware/sd_spi.c",
    "firmware/mc02_tf_card.c",
    "firmware/mc02_log_inputs.c",
    "firmware/fatfs/diskio.c",
    "firmware/fatfs/ff.c",
    "firmware/fatfs/ffunicode.c",
    "firmware/main_vmc_lqr.c"
)

$Objs = @()
Push-Location $SrcStage
try {
    foreach ($s in $Sources) {
        $obj = Join-Path $OutStage (([System.IO.Path]::GetFileNameWithoutExtension($s)) + ".o")
        $Flags = $McuFlags
        if ($s -eq "firmware/fatfs/ff.c" -or $s -eq "firmware/fatfs/ffunicode.c") { $Flags = $McuFlags + @("-w") }
        & $ArmGcc @Flags -c $s -o $obj
        if ($LASTEXITCODE -ne 0) { throw "Compile failed: $s" }
        $Objs += $obj
    }
    $ElfStage = Join-Path $OutStage "northstar_vmc_lqr.elf"
    $BinStage = Join-Path $OutStage "northstar_vmc_lqr.bin"
    $MapStage = Join-Path $OutStage "northstar_vmc_lqr.map"
    & $ArmGcc -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard `
        -nostdlib "-Wl,--gc-sections" "-Tfirmware/stm32h723vg_sector0.ld" `
        "-Wl,-Map=$($MapStage -replace '\\','/')" @Objs -lm -lgcc -o $ElfStage
    if ($LASTEXITCODE -ne 0) { throw "Link failed!" }
    & $ArmObjcopy -O binary $ElfStage $BinStage
    if ($LASTEXITCODE -ne 0) { throw "Objcopy failed!" }
    & $ArmSize $ElfStage
} finally {
    Pop-Location
}

$BinSize = (Get-Item $BinStage).Length
if ($BinSize -le 0 -or $BinSize -gt 131072) {
    throw "ABORT: Binary size $BinSize bytes exceeds 128 KiB Sector 0 limit!"
}
Write-Host ("PASS: northstar_vmc_lqr.bin = {0} bytes (<= 131072 B Sector 0)" -f $BinSize) -ForegroundColor Green

$DestFw = Join-Path $FwDir "build\firmware"
New-Item -ItemType Directory -Force -Path $DestFw | Out-Null
Copy-Item -Force $ElfStage (Join-Path $DestFw "northstar_vmc_lqr.elf")
Copy-Item -Force $BinStage (Join-Path $DestFw "northstar_vmc_lqr.bin")
Copy-Item -Force $MapStage (Join-Path $DestFw "northstar_vmc_lqr.map")

if (-not $Flash) {
    Write-Host "=== Build & Offline Tests Complete (no hardware flashed). Pass -Flash when ready. ===" -ForegroundColor Green
    exit 0
}

Write-Host "=== [3/3] Flashing Sector 0 via Horco CMSIS-DAP + OpenOCD ===" -ForegroundColor Yellow
$OpenOcd = (Get-Command openocd -ErrorAction Stop).Source
$OcdStage = Join-Path $StageDir "openocd"
New-Item -ItemType Directory -Force -Path $OcdStage | Out-Null
Copy-Item -Force (Join-Path $FwDir "flash\openocd\*") $OcdStage
$Cfg = (Join-Path $OcdStage "mc02_h7_horco_swd.cfg") -replace '\\', '/'
$Tcl = (Join-Path $OcdStage "flash_sector0_verified.tcl") -replace '\\', '/'
$ImgPosix = $BinStage -replace '\\', '/'
& $OpenOcd -f $Cfg -c "set IMAGE_BIN {$ImgPosix}" -f $Tcl
if ($LASTEXITCODE -ne 0) { throw "OpenOCD flash failed!" }
Write-Host "=== FLASH + READBACK VERIFY + RESET RUN COMPLETE ===" -ForegroundColor Green
