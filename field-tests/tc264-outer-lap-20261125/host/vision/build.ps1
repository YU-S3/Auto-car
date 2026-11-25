param()
$ErrorActionPreference = 'Stop'
$root = (Get-Item -LiteralPath (Join-Path $PSScriptRoot '../..')).FullName
$out = Join-Path $root 'host/build'
$null = New-Item -ItemType Directory -Force -Path $out
$exe = Join-Path $out 'vision-replay.exe'
Push-Location $root
try {
    & gcc -std=c11 -O2 -Wall -Wextra -Werror -municode -static-libgcc -Isrc/core/vision src/core/vision/line.c host/vision/imaging.c host/vision/replay.c -o host/build/vision-replay.exe -lole32 -lwindowscodecs -luuid -lshell32 -lm
    if ($LASTEXITCODE) { throw "C build failed ($LASTEXITCODE)" }
    Write-Output $exe
} finally { Pop-Location }
