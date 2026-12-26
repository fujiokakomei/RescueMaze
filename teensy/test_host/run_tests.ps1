# Host tests (no Arduino). Uses the Visual Studio C++ compiler (cl.exe).
#   powershell -ExecutionPolicy Bypass -File teensy\test_host\run_tests.ps1
# (ASCII only: Windows PowerShell 5.1 reads scripts without BOM as the ANSI code page.)

$ErrorActionPreference = "Stop"
$here = $PSScriptRoot
$teensy = Split-Path -Parent $here
$mapping = Join-Path (Split-Path -Parent $teensy) "mapping\src"
$out = Join-Path $here "build"
New-Item -ItemType Directory -Force $out | Out-Null

# Find vcvars64.bat
$vcvars = $null
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
if (Test-Path $vswhere) {
    $install = & $vswhere -latest -prerelease -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    if ($install) { $vcvars = Join-Path $install "VC\Auxiliary\Build\vcvars64.bat" }
}
if (-not $vcvars -or -not (Test-Path $vcvars)) {
    $vcvars = Get-ChildItem "C:\Program Files\Microsoft Visual Studio" -Recurse -Filter vcvars64.bat -ErrorAction SilentlyContinue |
        Select-Object -First 1 -ExpandProperty FullName
}
if (-not $vcvars) { throw "vcvars64.bat not found (install Visual Studio C++ build tools)" }

$sources = @(
    (Join-Path $here "test_main.cpp"),
    (Join-Path $teensy "src\core\Localization.cpp"),
    (Join-Path $teensy "src\core\ScanAnalysis.cpp"),
    (Join-Path $teensy "src\core\Relocalization.cpp"),
    (Join-Path $teensy "src\core\YdlidarParser.cpp"),
    (Join-Path $mapping "Mapping.cpp"),
    (Join-Path $mapping "Explorer.cpp"),
    (Join-Path $mapping "FornaxExplorer.cpp")
) | ForEach-Object { '"' + $_ + '"' }

$exe = Join-Path $out "tests.exe"
$cl = 'cl /nologo /std:c++17 /EHsc /O2 /W3 /utf-8 /D_CRT_SECURE_NO_WARNINGS /I"' + $mapping + '" /Fe"' + $exe + '" /Fo"' + $out + '\\" ' + ($sources -join ' ')
$batch = Join-Path $out "build.cmd"
Set-Content -Path $batch -Encoding ASCII -Value @(
    '@echo off',
    'set "PATH=%PATH%;%ProgramFiles(x86)%\Microsoft Visual Studio\Installer"',
    ('call "' + $vcvars + '" >nul'),
    $cl
)
cmd /c "`"$batch`""
if ($LASTEXITCODE -ne 0) { Write-Host "build failed"; exit 1 }
& $exe
exit $LASTEXITCODE
