# powershell script to build the pc/ example tests against the INSTALLED espp
# package. Run ../lib/build.ps1 first; it installs espp into <repo>/install,
# which we point find_package(espp) at via CMAKE_PREFIX_PATH.

# Stop at the first failing command, so a failed configure cannot be followed
# by a build or test run that silently does nothing. A native command's exit
# code is checked explicitly ($LASTEXITCODE): Windows PowerShell 5.1 has no
# $PSNativeCommandUseErrorActionPreference (PowerShell 7.3+).
$ErrorActionPreference = "Stop"

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$repoRoot = Split-Path -Parent $scriptDir
$prefix = Join-Path $repoRoot "install"
$buildDir = Join-Path $scriptDir "build"

cmake -S $scriptDir -B $buildDir `
  -DCMAKE_BUILD_TYPE=Release `
  "-DCMAKE_PREFIX_PATH=$prefix"
if ($LASTEXITCODE -ne 0) { throw "cmake configure failed (exit code $LASTEXITCODE)" }

cmake --build $buildDir --config Release --parallel 4
if ($LASTEXITCODE -ne 0) { throw "cmake build failed (exit code $LASTEXITCODE)" }
