param([switch]$InstallDependencies)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$env:PATH = 'C:\msys64\mingw64\bin;' + $env:PATH
if ($InstallDependencies) {
    & C:\msys64\usr\bin\pacman.exe -S --needed --noconfirm mingw-w64-x86_64-glfw mingw-w64-x86_64-vulkan-devel mingw-w64-x86_64-shaderc mingw-w64-x86_64-eigen3
    if ($LASTEXITCODE -ne 0) { throw 'Dependency installation failed' }
}
cmake -S $root -B (Join-Path $root 'build') -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=C:/msys64/mingw64/bin/g++.exe -DCMAKE_PREFIX_PATH=C:/msys64/mingw64
if ($LASTEXITCODE -ne 0) { throw 'CMake configure failed' }
cmake --build (Join-Path $root 'build') -j 3
if ($LASTEXITCODE -ne 0) { throw 'Build failed' }
ctest --test-dir (Join-Path $root 'build') --output-on-failure
if ($LASTEXITCODE -ne 0) { throw 'Core tests failed' }
