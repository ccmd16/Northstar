param(
    [ValidateRange(1024,65535)][int]$Port=8772,
    [switch]$NoBrowser,
    [switch]$Sim2Real,
    [switch]$Foreground,
    [string]$PythonExe=$env:NORTHSTAR_PYTHON
)
$ErrorActionPreference = 'Stop'
if ($Sim2Real -and -not $PSBoundParameters.ContainsKey('Port')) { $Port=8775 }
$url = "http://127.0.0.1:$Port/"
function Get-NorthstarService {
    try {
        $state = Invoke-RestMethod -Uri ($url + 'state') -TimeoutSec 2 -Method Get
        if ($state.app -eq 'Northstar' -and ([bool]$state.sim2real -eq [bool]$Sim2Real)) {
            if ($Sim2Real -and $null -eq $state.camera.mounts) { return 'legacy' }
            return 'ready'
        }
        return 'occupied'
    } catch {
        if ($_.Exception.Response) { return 'occupied' }
        return 'offline'
    }
}
$service = Get-NorthstarService
if ($service -eq 'legacy' -and -not $PSBoundParameters.ContainsKey('Port')) {
    # Leave live sessions and their in-memory trace buffers untouched.
    $Port = 8776
    $url = "http://127.0.0.1:$Port/"
    $service = Get-NorthstarService
}
if ($service -eq 'legacy') { throw "Older Northstar at $url - use a different -Port to preserve this session." }
if ($service -eq 'occupied') { throw "Another program uses $url - choose -Port 8773 or stop that program." }
if ($service -ne 'ready') {
    if (-not $PythonExe) {
        $localEnv = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
        $oldEnv = 'D:\stm32test\fake_wheelleg\v0.1\build\host-venv\Scripts\python.exe'
        if (Test-Path -LiteralPath $localEnv) { $PythonExe = $localEnv }
        elseif (Test-Path -LiteralPath $oldEnv) { $PythonExe = $oldEnv }
        else { $PythonExe = (Get-Command -Name python -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source }
    }
    $env:OPENBLAS_NUM_THREADS='1'
    $env:OMP_NUM_THREADS='1'
    $env:PYTHONIOENCODING='utf-8'
    $program = Join-Path $PSScriptRoot 'console.py'
    $modeArgs = @()
    if ($Sim2Real) { $modeArgs = @('--sim2real') }
    if ($Foreground) {
        & $PythonExe -B -X utf8 $program @modeArgs --port $Port
        exit $LASTEXITCODE
    }
    $logs = Join-Path $PSScriptRoot 'build'
    New-Item -Path $logs -ItemType Directory -Force | Out-Null
    $out = Join-Path $logs "console$Port.stdout.log"
    $err = Join-Path $logs "console$Port.stderr.log"
    $argsList = @('-B','-X','utf8',('"'+$program+'"')) + $modeArgs + @('--port',"$Port")
    $runner = Start-Process -FilePath $PythonExe -ArgumentList ($argsList -join ' ') -WorkingDirectory $PSScriptRoot -WindowStyle Hidden -RedirectStandardOutput $out -RedirectStandardError $err -PassThru
    $end = [DateTime]::UtcNow.AddSeconds(50)
    do {
        Start-Sleep -Milliseconds 350
        if ($runner.HasExited) { throw "Service exited. Check $err" }
        $service = Get-NorthstarService
    } until ($service -eq 'ready' -or [DateTime]::UtcNow -gt $end)
    if ($service -ne 'ready') { throw "No simulation response. Check $err" }
}
Write-Output "Northstar simulation - $url"
if (-not $NoBrowser) { [System.Diagnostics.Process]::Start((New-Object System.Diagnostics.ProcessStartInfo -Property @{ FileName=$url; UseShellExecute=$true })) | Out-Null }
