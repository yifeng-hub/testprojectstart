# Compile production control modules and application arbitration on Windows.
$ErrorActionPreference = 'Stop'
$controlRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'Visual Studio C++ Build Tools are required.' }
$msvc = Get-ChildItem -LiteralPath (Join-Path $vs 'VC/Tools/MSVC') -Directory | Sort-Object Name -Descending | Select-Object -First 1
$sdkRoot = Join-Path ${env:ProgramFiles(x86)} 'Windows Kits/10'
$sdk = Get-ChildItem -LiteralPath (Join-Path $sdkRoot 'Include') -Directory | Sort-Object Name -Descending | Select-Object -First 1
$controlOutput = Join-Path $controlRoot '.tmp/requirements-probe'
New-Item -ItemType Directory -Force -Path $controlOutput | Out-Null
$compiler = Join-Path $msvc.FullName 'bin/Hostx64/x64/cl.exe'
$commonArguments = @('/nologo', '/std:c11', '/W4', '/WX', '/source-charset:.936', '/execution-charset:utf-8', '/TC',
    '/I', 'Tests/Control/host_stub', '/I', 'Tests/Protocol/host_stub',
    '/I', 'Application/Inc', '/I', 'Task/Inc',
    '/I', 'BSP/Drivers/CANFD/Inc', '/I', 'BSP/Drivers/FLASH/Inc', '/I', 'Bootloader/Common',
    '/I', (Join-Path $msvc.FullName 'include'), '/I', (Join-Path $sdk.FullName 'ucrt'))
$linkArguments = @('/link', "/LIBPATH:$(Join-Path $msvc.FullName 'lib/x64')",
    "/LIBPATH:$(Join-Path $sdkRoot "Lib/$($sdk.Name)/ucrt/x64")",
    "/LIBPATH:$(Join-Path $sdkRoot "Lib/$($sdk.Name)/um/x64")")
Push-Location $controlRoot
try {
    $controlSources = @(Get-ChildItem 'Application/Src/Control' -Filter '*.c' | Sort-Object Name | ForEach-Object FullName)
    $testArguments = $commonArguments + @('Tests/Control/requirements_behavior_probe.c', 'Application/Src/canfd_protocol.c') +
        $controlSources + @("/Fo$controlOutput/", "/Fe$controlOutput/requirements_behavior_probe.exe") + $linkArguments
    & $compiler @testArguments
    if ($LASTEXITCODE -ne 0) { throw 'Control test compilation failed.' }
    & (Join-Path $controlOutput 'requirements_behavior_probe.exe')
    if ($LASTEXITCODE -ne 0) { throw 'Control tests failed.' }
} finally {
    Pop-Location
}
