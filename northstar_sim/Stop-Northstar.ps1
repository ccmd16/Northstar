param([ValidateRange(1024,65535)][int]$Port=8772)
$ErrorActionPreference = 'Stop'
$program = Join-Path $PSScriptRoot 'console.py'
$pattern = [regex]::Escape($program) + '"?\s+(?:--sim2real\s+)?--port\s+' + $Port + '\s*$'
$targets = @(Get-CimInstance -ClassName Win32_Process -Filter "Name='python.exe'" |
    Where-Object { $_.CommandLine -match $pattern })
if (-not $targets.Count) { Write-Output 'No matching local Northstar process.'; exit 0 }
$parents = @($targets | ForEach-Object { $_.ParentProcessId })
$leaves = @($targets | Where-Object { $parents -notcontains $_.ProcessId })
if ($leaves.Count -ne 1) { throw 'Ambiguous process list. No process stopped.' }
$child = $leaves[0]
$recheck = Get-CimInstance -ClassName Win32_Process -Filter "ProcessId=$($child.ProcessId)"
if (-not $recheck -or $recheck.CreationDate -ne $child.CreationDate -or $recheck.CommandLine -notmatch $pattern) {
    throw 'PID changed. No process stopped.'
}
Stop-Process -Id $child.ProcessId -ErrorAction Stop
Write-Output "Stopped local Northstar simulation on $Port."
