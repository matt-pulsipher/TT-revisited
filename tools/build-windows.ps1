# Run with Visual Studio 2022 (Desktop development with C++), Git and CMake.
param([switch]$VR)
$ErrorActionPreference = "Stop"
Push-Location (Join-Path $PSScriptRoot "..")
try {
    if (Test-Path .git) {
        git submodule update --init --depth 1 -- engine/gt3r engine/gt4r
        if ($LASTEXITCODE) { throw "Engine checkout failed" }
    }
    $include = (Resolve-Path tools/Survey.cmake).Path.Replace('\', '/')
    $xr = if ($VR) { "ON" } else { "OFF" }
    $out = if ($VR) { "build-windows-vr" } else { "build-windows" }
    cmake -S engine/gt4r -B $out -G "Visual Studio 17 2022" -A x64 `
        "-DCMAKE_PROJECT_GT4Revisited_INCLUDE=$include" -DCMAKE_BUILD_TYPE=Release `
        -DGT4R_BUILD_TESTS=OFF -DGT4R_BUILD_TOOLS=OFF -DGT3R_FETCH_SDL=ON `
        -DGT3R_SDL_SHARED=OFF -DTT_MOVIE_AC3=OFF "-DGT3R_XR=$xr"
    if ($LASTEXITCODE) { throw "CMake configuration failed" }
    cmake --build $out --config Release --parallel 4 --target ttr
    if ($LASTEXITCODE) { throw "TT build failed" }
    & "$out/Release/ttr.exe" --version
    if ($LASTEXITCODE) { throw "TT version check failed" }
} finally {
    Pop-Location
}
