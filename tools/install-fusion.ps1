param([string]$ApplicationDirectory='')
$ErrorActionPreference='Stop'
$projectRoot=Split-Path -Parent $PSScriptRoot
if(-not $ApplicationDirectory){$ApplicationDirectory=Join-Path $projectRoot 'release\ContourCNC-Native-1.0.0'}
$ApplicationDirectory=(Resolve-Path -LiteralPath $ApplicationDirectory).Path
$helper=Join-Path $ApplicationDirectory 'ContourTransfer.exe'
if(-not (Test-Path -LiteralPath $helper)){throw 'Build/install ContourCNC 1.8 with ContourTransfer.exe first'}
$target=Join-Path $env:APPDATA 'Autodesk\Autodesk Fusion 360\API\AddIns\ContourCNCSend'
New-Item -ItemType Directory -Path $target -Force | Out-Null
$source=Join-Path $projectRoot 'integrations\fusion\ContourCNCSend'
foreach($name in @('ContourCNCSend.manifest','ContourCNCSend.py','transfer.py')){
  Copy-Item -LiteralPath (Join-Path $source $name) -Destination (Join-Path $target $name) -Force
}
@{helper=$helper;data=(Join-Path $ApplicationDirectory 'data')} | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $target 'config.json') -Encoding UTF8
Write-Output "Installed $target. In Fusion: Utilities > Add-ins > Scripts and Add-ins > ContourCNCSend > Run (Run on Startup)."
