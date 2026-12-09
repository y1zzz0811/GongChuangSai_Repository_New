$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
Push-Location $projectRoot
try {
    $common = @('-std=c11','-DROUTE_LIBRARY_TEST','-Wall','-Wextra','-Werror','-ITests/host/include','-ICore/Inc')
    $io = @('Core/Src/route_library.c','Core/Src/arm_units.c','Core/Src/emm_bus.c','Core/Src/app_console.c','Core/Src/qr_bridge.c','Core/Src/mission.c','Core/Src/servo.c','Core/Src/light_ws2812.c','Tests/host/servo_hal_stub.c')
    $heading = @('Core/Src/heading.c','Core/Src/imu.c','Core/Src/route_scene.c','Tests/host/imu_hal_stub.c')
    $competition = $heading + @('Core/Src/arm_bench.c','Core/Src/motor_bench.c','Core/Src/competition.c','Core/Src/route2.c')
    $specs = @(
        @{Name='armbench'; Sources=@()},
        @{Name='motorbench'; Sources=$heading},
        # The original integration main asserts historical held-object rechecks
        # and serial corrections. Use the current suite, which reuses its UART
        # fixtures and exercises the production C6.67 state machines.
        @{Name='competition'; TestSource='Tests/host/test_C6_67_A9.c'; Sources=$competition},
        @{Name='heading'; Sources=$competition},
        @{Name='qr_bridge'; TestSource='Tests/host/test_hmi_results.c'; Sources=@()},
        @{Name='servo'; Sources=@()}
    )
    foreach ($spec in $specs) {
        $testSource = if ($spec.TestSource) { $spec.TestSource } else { "Tests/host/test_$($spec.Name).c" }
        $testExe = "Tests/host/test_$($spec.Name).exe"
        $compileArgs = $common + @($spec.Flags | Where-Object { $_ }) + @($testSource) + $spec.Sources + $io + @('-o',$testExe)
        & gcc @compileArgs
        if ($LASTEXITCODE -ne 0) { throw "Host compilation failed: $($spec.Name)" }
        & (Join-Path $projectRoot $testExe)
        if ($LASTEXITCODE -ne 0) { throw "Host regression failed: $($spec.Name)" }
    }
} finally { Pop-Location }
