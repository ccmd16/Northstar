<#
.SYNOPSIS
  Build Northstar Upper MC02-H7 Gimbal Firmware (northstar_upper_gimbal.elf / .bin).
#>
param(
    [switch]$DebugBuild
)

$ErrorActionPreference = "Stop"
$ProjDir = Split-Path -Parent $MyInvocation.MyCommand.Path

function Find-Tool([string]$Name, [string[]]$ExtraDirs) {
    $cmd = Get-Command $Name -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    foreach ($d in $ExtraDirs) {
        $p = Join-Path $d "$Name.exe"
        if (Test-Path $p) { return $p }
    }
    throw "Required tool not found: $Name"
}

$ArmBin   = "C:\Users\28111\AppData\Local\ARBATOS\toolchains\xpack-arm-none-eabi-gcc-15.2.1-1.1\bin"
$NinjaDir = "D:\ARBATOS\local\cache\zephyrproject\.venv\Scripts"
$VsNinja  = "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja"

$ArmGcc = Find-Tool "arm-none-eabi-gcc" @($ArmBin)
$ArmObj = Find-Tool "arm-none-eabi-objcopy" @($ArmBin)
$Ninja  = Find-Tool "ninja" @($NinjaDir, $VsNinja)
$Cmake  = Find-Tool "cmake" @("C:\Program Files\CMake\bin")

$env:PATH = (Split-Path -Parent $ArmGcc) + ";" + (Split-Path -Parent $Ninja) + ";" + (Split-Path -Parent $Cmake) + ";" + $env:PATH

$Preset = if ($DebugBuild) { "NorthstarUpper" } else { "NorthstarUpper-Release" }
$StageBuild = Join-Path ([IO.Path]::GetTempPath()) ("ns_upper_build_" + $Preset)
if (Test-Path $StageBuild) { Remove-Item -Recurse -Force $StageBuild }

Write-Host "=== Configuring & Building Upper MC02 ($Preset) ===" -ForegroundColor Cyan
& $Cmake --preset $Preset -S $ProjDir -B $StageBuild
if ($LASTEXITCODE -ne 0) { throw "CMake configure failed!" }
& $Cmake --build $StageBuild
if ($LASTEXITCODE -ne 0) { throw "CMake build failed!" }

$Elf = Join-Path $StageBuild "stm32_play.elf"
$OutDir = Join-Path $ProjDir "build\firmware"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
$OutElf = Join-Path $OutDir "northstar_upper_gimbal.elf"
$OutBin = Join-Path $OutDir "northstar_upper_gimbal.bin"
$OutMap = Join-Path $OutDir "northstar_upper_gimbal.map"

Copy-Item -Force $Elf $OutElf
if (Test-Path (Join-Path $StageBuild "stm32_play.map")) {
    Copy-Item -Force (Join-Path $StageBuild "stm32_play.map") $OutMap
}
& $ArmObj -O binary $OutElf $OutBin
if ($LASTEXITCODE -ne 0) { throw "Objcopy failed!" }

$BinSize = (Get-Item $OutBin).Length
Write-Host ("PASS: northstar_upper_gimbal.bin = {0} bytes -> {1}" -f $BinSize, $OutBin) -ForegroundColor Green
