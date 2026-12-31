<#
.SYNOPSIS
  Build and (optionally) flash Northstar MC02 chassis firmware
  (northstar_balance_fixed_height.bin) to DM-MC02-H7 (STM32H723VGT6) via Horco CMSIS-DAP + OpenOCD.

.EXAMPLE
  # Build only (no hardware needed):
  .\build_and_flash_balance.ps1

  # Build + Verified Sector-0 Flash (ensure 24V actuator power is isolated first!):
  .\build_and_flash_balance.ps1 -Flash

  # Instant rollback to original v4-monitor.bin:
  .\build_and_flash_balance.ps1 -RollbackV4
#>
param(
    [switch]$Flash,
    [switch]$RollbackV4
)

$ErrorActionPreference = "Stop"
if ($Flash -and $RollbackV4) { throw "Choose either flash or rollback" }
$FwDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$HandoffDir = Join-Path (Split-Path -Parent $FwDir) "northstar-handoff"
# Isolate this build from other checkouts and parallel builds.
$StageDir = Join-Path ([IO.Path]::GetTempPath()) ("ns_fw_" + [Guid]::NewGuid().ToString("N"))

if ($RollbackV4) {
    $RollbackImage = Join-Path $HandoffDir "recovery\v4-monitor.bin"
    if ((Get-FileHash -LiteralPath $RollbackImage -Algorithm SHA256).Hash -ne
        "305f06e7b37a1d0604727ec6f027d17a5754d86fa1a1e604830f77fab4067623") {
        throw "Unexpected v4 recovery image"
    }
    $OpenOcd = (Get-Command openocd -ErrorAction Stop).Source
    $OcdStage = Join-Path $StageDir "openocd"
    New-Item -ItemType Directory -Force -Path $OcdStage | Out-Null
    Copy-Item -Force (Join-Path $FwDir "flash\openocd\*") $OcdStage
    Copy-Item -LiteralPath $RollbackImage -Destination (Join-Path $OcdStage "v4-monitor.bin")
    $Cfg = (Join-Path $OcdStage "mc02_h7_horco_swd.cfg") -replace '\\', '/'
    $Tcl = (Join-Path $OcdStage "rollback_v4_monitor.tcl") -replace '\\', '/'
    $V4Bin = (Join-Path $OcdStage "v4-monitor.bin") -replace '\\', '/'
    Write-Host "=== Rolling back to v4-monitor.bin ===" -ForegroundColor Yellow
    & $OpenOcd -f $Cfg -c "set V4_ROLLBACK_BIN {$V4Bin}" -f $Tcl
    exit $LASTEXITCODE
}

$ArmGcc = (Get-Command arm-none-eabi-gcc -ErrorAction Stop).Source
$ArmObjcopy = (Get-Command arm-none-eabi-objcopy -ErrorAction Stop).Source
$ArmSize = (Get-Command arm-none-eabi-size -ErrorAction Stop).Source

Write-Host "=== [1/3] Staging sources to ASCII directory: $StageDir ===" -ForegroundColor Cyan
$SrcStage = Join-Path $StageDir "src_tree"
$OutStage = Join-Path $StageDir "out"
New-Item -ItemType Directory -Force -Path $SrcStage, $OutStage | Out-Null

foreach ($sub in @("include", "src", "firmware")) {
    Copy-Item -Recurse -Force (Join-Path $FwDir $sub) (Join-Path $SrcStage $sub)
}

Write-Host "=== [2/3] Cross-compiling northstar_balance_fixed_height.elf/.bin (Cortex-M7) ===" -ForegroundColor Cyan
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
    "src/chassis/ns_balance.c",
    "firmware/startup_stm32h723.c",
    "firmware/mc02_bmi088_spi2.c",
    "firmware/main_balance_chassis.c"
)

$Objs = @()
Push-Location $SrcStage
try {
    foreach ($s in $Sources) {
        $obj = Join-Path $OutStage (([System.IO.Path]::GetFileNameWithoutExtension($s)) + ".o")
        & $ArmGcc @McuFlags -c $s -o $obj
        if ($LASTEXITCODE -ne 0) { throw "Compile failed: $s" }
        $Objs += $obj
    }

    $ElfStage = Join-Path $OutStage "northstar_balance_fixed_height.elf"
    $BinStage = Join-Path $OutStage "northstar_balance_fixed_height.bin"
    $MapStage = Join-Path $OutStage "northstar_balance_fixed_height.map"

    & $ArmGcc -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard `
        -nostdlib "-Wl,--gc-sections" "-Tfirmware/stm32h723vg_sector0.ld" `
        "-Wl,-Map=$($MapStage -replace '\\','/')" @Objs -lm -lgcc -o $ElfStage
    if ($LASTEXITCODE -ne 0) { throw "Link failed!" }

    & $ArmObjcopy -O binary $ElfStage $BinStage
    if ($LASTEXITCODE -ne 0) { throw "Objcopy failed!" }

    & $ArmSize $ElfStage
    if ($LASTEXITCODE -ne 0) { throw "Size inspection failed" }
} finally {
    Pop-Location
}

$BinSize = (Get-Item $BinStage).Length
if ($BinSize -le 0 -or $BinSize -gt 131072) {
    throw "ABORT: Binary size $BinSize bytes exceeds 128 KiB Sector 0 limit!"
}
Write-Host ("PASS: northstar_balance_fixed_height.bin = {0} bytes (<= 131072 B Sector 0)" -f $BinSize) -ForegroundColor Green

$DestFw = Join-Path $FwDir "build\firmware"
New-Item -ItemType Directory -Force -Path $DestFw | Out-Null
Copy-Item -Force $ElfStage (Join-Path $DestFw "northstar_balance_fixed_height.elf")
Copy-Item -Force $BinStage (Join-Path $DestFw "northstar_balance_fixed_height.bin")
Copy-Item -Force $MapStage (Join-Path $DestFw "northstar_balance_fixed_height.map")

if (-not $Flash) {
    Write-Host "=== Build complete (no flash). Run with -Flash to program DM-MC02-H7. ===" -ForegroundColor Green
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
if ($LASTEXITCODE -ne 0) { throw "OpenOCD flash failed (exit $LASTEXITCODE)!" }
Write-Host "=== FLASH + READBACK VERIFY + RESET RUN COMPLETE ===" -ForegroundColor Green
