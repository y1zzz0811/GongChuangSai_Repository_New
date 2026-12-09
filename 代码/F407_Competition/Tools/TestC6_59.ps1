param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path $PSScriptRoot -Parent
$sources = @('app_console','arm_bench','arm_units','competition','emm_bus','mission',
             'motor_bench','qr_bridge','route_library','route_scene','route2','servo','light_ws2812') |
    ForEach-Object { "Core/Src/$_.c" }
Push-Location $projectRoot
try {
    & $Compiler -std=c11 -O0 -Wall -Wextra -Werror -ITests/host/include -ICore/Inc `
        Tests/host/test_C6_59.c Tests/host/servo_hal_stub.c @sources -o Tests/host/test_C6_59.exe
    if ($LASTEXITCODE -ne 0) { throw 'C6.59 host compilation failed.' }
    $result = & './Tests/host/test_C6_59.exe'
    $code = $LASTEXITCODE
    $result | Tee-Object -FilePath Tests/host/C6_59_motion.log
    if ($code -ne 0) { throw 'C6.59 visual speed verification failed.' }
    & (Join-Path $PSScriptRoot 'TestC6_58.ps1') -Compiler $Compiler
} finally { Pop-Location }
