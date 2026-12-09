$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path $PSScriptRoot -Parent
$env:Path = (Split-Path (Get-Command gcc -ErrorAction Stop).Source) + ';' + $env:Path
Push-Location $projectRoot
try {
    $sources = @('app_console','arm_bench','arm_units','competition','emm_bus','mission',
                 'motor_bench','qr_bridge','route_library','route_scene','route2','servo','light_ws2812','heading','imu') |
        ForEach-Object { "Core/Src/$_.c" }
    & gcc -std=c11 -Wall -Wextra -Werror -ITests/host/include -ICore/Inc `
        Tests/host/test_C6_67_A8.c Tests/host/servo_hal_stub.c Tests/host/imu_hal_stub.c @sources -o Tests/host/test_C6_67_A8.exe
    if ($LASTEXITCODE -ne 0) { throw 'A8 host compilation failed.' }
    & ./Tests/host/test_C6_67_A8.exe
    if ($LASTEXITCODE -ne 0) { throw 'A8 scan/height/ACK regression failed.' }
} finally { Pop-Location }
