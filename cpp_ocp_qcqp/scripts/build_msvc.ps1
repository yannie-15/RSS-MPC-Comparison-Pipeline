$ErrorActionPreference = 'Stop'

$ProjectRoot = Split-Path -Parent $PSScriptRoot
$VsWhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
if (-not (Test-Path -LiteralPath $VsWhere)) {
    throw 'Visual Studio Installer (vswhere.exe) was not found.'
}
$VisualStudio = & $VsWhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $VisualStudio) {
    throw 'MSVC x64 build tools were not found.'
}
$VcVars = Join-Path $VisualStudio 'VC\Auxiliary\Build\vcvars64.bat'
$Prefix = ($ProjectRoot -replace '\\', '/') + '/vendor/install'

function Invoke-MsvcCommand([string]$Command) {
    & cmd.exe /d /s /c "`"$VcVars`" >nul && $Command"
    if ($LASTEXITCODE -ne 0) {
        throw "MSVC command failed with exit code ${LASTEXITCODE}: $Command"
    }
}

Invoke-MsvcCommand "cmake -S `"$ProjectRoot\vendor\blasfeo`" -B `"$ProjectRoot\build-deps\blasfeo`" -G Ninja -DTARGET=GENERIC -DBUILD_SHARED_LIBS=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$Prefix"
Invoke-MsvcCommand "cmake --build `"$ProjectRoot\build-deps\blasfeo`" --target install"
Invoke-MsvcCommand "cmake -S `"$ProjectRoot\vendor\hpipm`" -B `"$ProjectRoot\build-deps\hpipm`" -G Ninja -DTARGET=GENERIC -DBUILD_SHARED_LIBS=OFF -DHPIPM_TESTING=OFF -DBLASFEO_PATH=$Prefix -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$Prefix"
Invoke-MsvcCommand "cmake --build `"$ProjectRoot\build-deps\hpipm`" --target install"
Invoke-MsvcCommand "cmake -S `"$ProjectRoot`" -B `"$ProjectRoot\build`" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo"
Invoke-MsvcCommand "cmake --build `"$ProjectRoot\build`""
Invoke-MsvcCommand "ctest --test-dir `"$ProjectRoot\build`" --output-on-failure"
