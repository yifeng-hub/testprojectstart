# 在 Windows 主机编译真实 C 模块，模拟 Flash 和系统复位，不连接硬件。
$ErrorActionPreference = 'Stop'
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw '需要安装 Visual Studio C++ Build Tools。' }
$msvc = Get-ChildItem -LiteralPath (Join-Path $vs 'VC/Tools/MSVC') -Directory | Sort-Object Name -Descending | Select-Object -First 1
$sdkRoot = Join-Path ${env:ProgramFiles(x86)} 'Windows Kits/10'
$sdk = Get-ChildItem -LiteralPath (Join-Path $sdkRoot 'Include') -Directory | Sort-Object Name -Descending | Select-Object -First 1
$output = Join-Path $root '.tmp/host-tests'
New-Item -ItemType Directory -Force -Path $output | Out-Null
Push-Location $root
try {
    $args = @('/nologo', '/std:c11', '/W4', '/WX', '/source-charset:.936', '/execution-charset:utf-8', '/TC',
        '/I', 'Tests/Protocol/host_stub', '/I', 'Application/Inc',
        '/I', 'Task/Inc',
        '/I', 'BSP/Drivers/CANFD/Inc', '/I', 'BSP/Drivers/FLASH/Inc', '/I', 'Bootloader/Common',
        '/I', (Join-Path $msvc.FullName 'include'), '/I', (Join-Path $sdk.FullName 'ucrt'),
        'Tests/Protocol/host_protocol_test.c', 'Application/Src/canfd_protocol.c',
        'Application/Src/mainboard_control.c', 'Application/Src/mainboard_registers.c', 'Application/Src/canfd_local_update.c', 'Bootloader/Common/ota_storage.c',
        'Bootloader/Common/boot_flow.c', "/Fo$output/", "/Fe$output/canfd_host_test.exe", '/link',
        "/LIBPATH:$(Join-Path $msvc.FullName 'lib/x64')",
        "/LIBPATH:$(Join-Path $sdkRoot "Lib/$($sdk.Name)/ucrt/x64")",
        "/LIBPATH:$(Join-Path $sdkRoot "Lib/$($sdk.Name)/um/x64")")
    & (Join-Path $msvc.FullName 'bin/Hostx64/x64/cl.exe') @args
    if ($LASTEXITCODE -ne 0) { throw '主机测试编译失败。' }
    & (Join-Path $output 'canfd_host_test.exe')
    if ($LASTEXITCODE -ne 0) { throw '主机回归测试失败。' }
} finally {
    Pop-Location
}
