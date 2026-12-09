$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
# Put the compiler's DLL directory first for its cc1 subprocess as well.
$env:Path = (Split-Path (Get-Command gcc -ErrorAction Stop).Source) + ';' + $env:Path
Push-Location $projectRoot
try {
    $sources = @('Tests/host/test_C6_67_A5.c','Core/Src/arm_bench.c','Core/Src/motor_bench.c',
        'Core/Src/competition.c','Core/Src/route2.c','Core/Src/route_scene.c','Core/Src/route_library.c',
        'Core/Src/arm_units.c','Core/Src/emm_bus.c','Core/Src/app_console.c','Core/Src/qr_bridge.c',
        'Core/Src/mission.c','Core/Src/servo.c','Core/Src/light_ws2812.c','Tests/host/servo_hal_stub.c',
        'Core/Src/heading.c','Core/Src/imu.c','Tests/host/imu_hal_stub.c')
    & gcc '-std=c11' '-DROUTE_LIBRARY_TEST' '-Wall' '-Wextra' '-Werror' '-ITests/host/include' '-ICore/Inc' @sources '-o' 'Tests/host/test_route3_current.exe'
    if ($LASTEXITCODE -ne 0) { throw 'Host compilation failed.' }
    & .\Tests\host\test_route3_current.exe --route3
    if ($LASTEXITCODE -ne 0) { throw 'Route3 regression failed.' }
} finally { Pop-Location }
