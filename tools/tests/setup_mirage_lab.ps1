param(
    [string]$LabRoot = "$PSScriptRoot\..\..\build\mirage-lab",
    [switch]$Update
)
$ErrorActionPreference = 'Stop'
$LabRoot = [IO.Path]::GetFullPath($LabRoot)
$server = Join-Path $LabRoot 'server'
$game = Join-Path $server 'csgo'
$kit = Join-Path $PSScriptRoot '..\..\labkit\server_overlay\csgo\addons'
if (!(Test-Path "$kit\sourcemod\plugins\sweet_lab.smx")) {
    throw 'Place the supplied labkit at the repository root.'
}
if ($Update -or !(Test-Path "$server\srcds.exe")) {
    Push-Location "$LabRoot\steamcmd"
    try {
        & .\steamcmd.exe +force_install_dir $server +login anonymous +app_update 740 validate +quit
        if ($LASTEXITCODE) { throw "SteamCMD exited with $LASTEXITCODE" }
    } finally { Pop-Location }
}
if (!(Test-Path "$server\srcds.exe") -or !(Test-Path "$game\maps\de_mirage.bsp")) {
    throw 'Missing dedicated server or stock Mirage.'
}
# Some Windows installations don't search bin for the dependencies of
# dedicated.dll. Use the same SteamCMD files next to the executable.
foreach ($file in 'tier0.dll','vstdlib.dll','steam_api.dll') {
    $target = Join-Path $server $file
    $source = Join-Path "$server\bin" $file
    if (!(Test-Path -LiteralPath $target)) {
        New-Item -ItemType HardLink -Path $target -Target $source | Out-Null
    } elseif ((Get-FileHash $target).Hash -ne (Get-FileHash $source).Hash) {
        throw "Local DLL differs from SteamCMD version at $target"
    }
}
# The map and navigation mesh must come from the dedicated server depot.
# Load only the bot harness alongside MetaMod and SourceMod.
$addons = Join-Path $game 'addons'
New-Item -ItemType Directory -Force "$addons\sourcemod\plugins","$addons\sourcemod\data" | Out-Null
foreach ($entry in 'metamod','metamod.vdf','metamod_x64.vdf') {
    Copy-Item -LiteralPath "$kit\$entry" -Destination $addons -Recurse -Force
}
foreach ($entry in 'bin','configs','extensions','gamedata','translations') {
    Copy-Item -LiteralPath "$kit\sourcemod\$entry" -Destination "$addons\sourcemod" -Recurse -Force
}
Copy-Item -LiteralPath "$kit\sourcemod\plugins\sweet_lab.smx" -Destination "$addons\sourcemod\plugins" -Force
Get-Content "$game\steam.inf"
Get-FileHash "$game\maps\de_mirage.bsp" | Format-List
