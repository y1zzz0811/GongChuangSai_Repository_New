param([int]$Limit = 524288) # STM32F407VETx IROM 0x08000000..0x0807FFFF; licensed Keil.
$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$mapPath = Join-Path $projectRoot 'MDK-ARM\F407_Competition\F407_Competition.map'
$mapText = Get-Content -LiteralPath $mapPath -Raw
$sizeMatch = [regex]::Match($mapText, 'Total ROM Size \(Code \+ RO Data \+ RW Data\)\s+(\d+)')
if (-not $sizeMatch.Success) { throw 'No final ROM size in map; run a successful full build first.' }
$romSize = [int]$sizeMatch.Groups[1].Value
if ($romSize -gt $Limit) { throw "ROM $romSize exceeds $Limit bytes." }
$remaining = $Limit - $romSize
Write-Output "ROM=$romSize bytes; limit=$Limit; remaining=$remaining bytes. ZI is RAM, not ROM."
if ($remaining -lt 2048) { Write-Warning 'Less than 2 KiB remains; inspect the map before adding a feature.' }
@{romBytes=$romSize; limitBytes=$Limit; remainingBytes=$remaining} | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $projectRoot 'MDK-ARM\size_report.json') -Encoding UTF8
