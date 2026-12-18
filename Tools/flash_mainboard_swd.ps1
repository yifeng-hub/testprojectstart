[CmdletBinding()]
param(
    [string]$Image = '',
    [double]$MHz = 2,
    [string]$Pack = '',
    [switch]$CheckImage,
    [switch]$Factory,
    [string]$BootImage = '',
    [string]$Keil = ''
)
$ErrorActionPreference = 'Stop'
$toolArgs = @("$PSScriptRoot/flash_mainboard_swd.py", '--mhz', $MHz.ToString([Globalization.CultureInfo]::InvariantCulture))
if ($Image) { $toolArgs += @('--image', $Image) }
if ($Pack) { $toolArgs += @('--pack', $Pack) }
if ($CheckImage) { $toolArgs += '--check-image' }
if ($Factory) { $toolArgs += '--factory' }
if ($BootImage) { $toolArgs += @('--boot-image', $BootImage) }
if ($Keil) { $toolArgs += @('--keil', $Keil) }
& py -3.12 -X utf8 -u @toolArgs
exit $LASTEXITCODE
