param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path $PSScriptRoot -Parent
$sourceNames = @('app_console','arm_bench','arm_units','competition','emm_bus','mission',
                 'motor_bench','qr_bridge','route_library','route_scene','route2','servo','light_ws2812')
$sources = $sourceNames | ForEach-Object { "Core/Src/$_.c" }
Push-Location $projectRoot
try {
    & $Compiler -std=c11 -O0 -Wall -Wextra -Werror -ITests/host/include -ICore/Inc `
        Tests/host/test_C6_58.c Tests/host/servo_hal_stub.c @sources -o Tests/host/test_C6_58.exe
    if ($LASTEXITCODE -ne 0) { throw 'C6.58 host compilation failed.' }
    & './Tests/host/test_C6_58.exe'
    if ($LASTEXITCODE -ne 0) { throw 'C6.58 parameter/motion verification failed.' }
    & (Join-Path $PSScriptRoot 'TestC6_57.ps1') -Compiler $Compiler
} finally { Pop-Location }
