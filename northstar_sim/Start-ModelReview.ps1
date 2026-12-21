$ErrorActionPreference = 'Stop'
$pythonExe = $env:NORTHSTAR_PYTHON
if (-not $pythonExe) {
    $localEnv = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
    $oldEnv = 'D:\stm32test\fake_wheelleg\v0.1\build\host-venv\Scripts\python.exe'
    if (Test-Path -LiteralPath $localEnv) { $pythonExe = $localEnv }
    elseif (Test-Path -LiteralPath $oldEnv) { $pythonExe = $oldEnv }
    else { $pythonExe = (Get-Command -Name python -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source }
}
$env:PYTHONIOENCODING = 'utf-8'
& $pythonExe -B (Join-Path $PSScriptRoot 'review_model.py') --serve --port 8774
