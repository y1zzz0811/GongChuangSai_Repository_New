param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path $PSScriptRoot -Parent
$sources = @('app_console','arm_bench','arm_units','competition','emm_bus','mission',
             'motor_bench','qr_bridge','route_library','route_scene','route2','servo','light_ws2812') |
    ForEach-Object { "Core/Src/$_.c" }
Push-Location $projectRoot
try {
    & $Compiler -std=c11 -O0 -Wall -Wextra -Werror -ITests/host/include -ICore/Inc `
        Tests/host/test_C6_67_A8.c Tests/host/servo_hal_stub.c @sources -o Tests/host/test_C6_67.exe
    if ($LASTEXITCODE -ne 0) { throw 'C6.67 host compilation failed.' }
    $results = & './Tests/host/test_C6_67.exe'
    $code = $LASTEXITCODE
    $results | Set-Content -Encoding utf8 Tests/host/C6_67_planning.log
    if ($code -ne 0) { throw 'C6.67 planned correction / RAW visit verification failed.' }
    Write-Output ('PASS C6.67 motion groups: ' + ($results | Where-Object { $_ -match '^PASS ' }).Count)
    & python Tools/CheckWebDefaults.py
    if ($LASTEXITCODE -ne 0) { throw 'Compiled firmware/web defaults mismatch.' }
    & python Tools/TestPiCompatibility.py
    if ($LASTEXITCODE -ne 0) { throw 'Pi stability/protocol regression failed.' }
    & python Tools/CheckTimingBaseline.py
    if ($LASTEXITCODE -ne 0) { throw 'Existing timeouts/deadlines changed.' }
} finally { Pop-Location }
