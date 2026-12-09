param([string]$Keil = '', [string]$LogName = 'build_C6_67.log')
$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
if (-not $Keil) { $Keil = [IO.Path]::GetFullPath((Join-Path $projectRoot '..\..\UV4\UV4.exe')) }
if (-not (Test-Path -LiteralPath $Keil)) { throw 'Pass -Keil with the installed UV4.exe path.' }
$buildDir = Join-Path $projectRoot 'MDK-ARM'
if ($LogName -notmatch '^[A-Za-z0-9_.-]+\.log$') { throw 'LogName must be a plain .log filename.' }
$startedUtc = [DateTime]::UtcNow
$buildProcess = Start-Process -FilePath $Keil -ArgumentList "-r F407_Competition.uvprojx -o $LogName" -WorkingDirectory $buildDir -WindowStyle Hidden -PassThru -Wait
$logPath = Join-Path $buildDir $LogName
if (-not (Test-Path -LiteralPath $logPath) -or (Get-Item -LiteralPath $logPath).LastWriteTimeUtc -lt $startedUtc) { throw 'No fresh build log was generated.' }
$log = Get-Content -LiteralPath $logPath -Raw
Write-Output $log
if ($buildProcess.ExitCode -notin @(0,1) -or $log -notmatch '0 Error\(s\)' -or $log -notmatch 'creating hex file') { throw 'Build failed; do not use an older HEX/map.' }
foreach ($name in @('F407_Competition.hex','F407_Competition.map','F407_Competition.axf')) {
    $artifact = Join-Path $buildDir ('F407_Competition\' + $name)
    if (-not (Test-Path -LiteralPath $artifact) -or (Get-Item -LiteralPath $artifact).LastWriteTimeUtc -lt $startedUtc) { throw "No fresh $name was generated; do not use stale output." }
}
$fromElf = [IO.Path]::GetFullPath((Join-Path (Split-Path $Keil -Parent) '..\ARM\ARMCLANG\bin\fromelf.exe'))
if (-not (Test-Path -LiteralPath $fromElf)) { throw 'FromELF was not found; no fresh BIN can be delivered.' }
$binaryPath = Join-Path $buildDir 'F407_Competition\F407_Competition.bin'
& $fromElf --bin --output $binaryPath (Join-Path $buildDir 'F407_Competition\F407_Competition.axf')
if ($LASTEXITCODE -ne 0 -or (Get-Item -LiteralPath $binaryPath).LastWriteTimeUtc -lt $startedUtc) {
    throw 'BIN export failed; do not use an older BIN.'
}
& (Join-Path $PSScriptRoot 'CheckSize.ps1')
