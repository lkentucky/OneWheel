param(
    [Parameter(Mandatory)]
    [string]$TemplateRoot
)

$ErrorActionPreference = 'Stop'
$template = Join-Path (Resolve-Path -LiteralPath $TemplateRoot).Path 'CYT4bb7_Car'
$sourceLibraries = Join-Path $template 'libraries'
$sourceHead = Join-Path $sourceLibraries 'zf_common/zf_common_headfile.h'
$sourceBoot = Join-Path $template 'project/iar/project_config/cyt4bb7_cm_7_0.ewx'
$sourceLinker = Join-Path $template 'project/iar/icf/linker_directives_tviibh.icf'
$targetLinkerDir = Join-Path $PSScriptRoot 'project/iar/icf'
$targetLinker = Join-Path $targetLinkerDir 'linker_directives_tviibh.icf'
$targetLibraries = Join-Path $PSScriptRoot 'libraries'
$targetBoot = Join-Path $PSScriptRoot 'project/iar/project_config/cyt4bb7_cm_7_0.ewx'

if (!(Test-Path -LiteralPath $sourceHead -PathType Leaf) -or
    !(Test-Path -LiteralPath $sourceBoot -PathType Leaf) -or
    !(Test-Path -LiteralPath $sourceLinker -PathType Leaf)) {
    throw 'Pass the root of the HDUASC-SmartCar-21st-FlyOverMinefield checkout.'
}

# Preserve the bytes in the vendor header's non-ASCII comments.
$byteEncoding = [Text.Encoding]::GetEncoding(28591)
$head = [IO.File]::ReadAllText($sourceHead, $byteEncoding)
$marker = $head.IndexOf('//=====================================================Project Code', [StringComparison]::Ordinal)
if ($marker -lt 0) {
    throw 'The SDK umbrella header differs from the documented reference revision.'
}

if (!(Test-Path -LiteralPath $targetLibraries)) {
    Copy-Item -LiteralPath $sourceLibraries -Destination $targetLibraries -Recurse
    $targetHead = Join-Path $targetLibraries 'zf_common/zf_common_headfile.h'
    [IO.File]::WriteAllText($targetHead, $head.Substring(0, $marker) + "#endif`r`n", $byteEncoding)
}
if (!(Test-Path -LiteralPath $targetBoot)) {
    Copy-Item -LiteralPath $sourceBoot -Destination $targetBoot
}
if (!(Test-Path -LiteralPath $targetLinker)) {
    New-Item -ItemType Directory -Path $targetLinkerDir -Force | Out-Null
    Copy-Item -LiteralPath $sourceLinker -Destination $targetLinker
}
