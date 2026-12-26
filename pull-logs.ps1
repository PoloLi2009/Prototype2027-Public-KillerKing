# Run from PowerShell. Use -Watch to pull completed runs after each STOP.
[CmdletBinding()]
param(
    [string]$Serial = $env:ANDROID_SERIAL,
    [string]$Connect,
    [switch]$Watch,
    [switch]$IncludePartial,
    [string]$OutputFolder,
    [string]$AdbPath
)

$ErrorActionPreference = 'Stop'
if (!$OutputFolder) { $OutputFolder = Join-Path $PSScriptRoot 'RunLogs' }
$remote = '/sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RunLogs'
if (!$AdbPath) {
    $adb = Get-Command adb.exe -ErrorAction SilentlyContinue
    if ($adb) { $AdbPath = $adb.Source }
    foreach ($sdk in @($env:ANDROID_HOME, $env:ANDROID_SDK_ROOT, "$HOME\AppData\Local\Android\Sdk")) {
        if (!$AdbPath -and $sdk -and (Test-Path -LiteralPath "$sdk\platform-tools\adb.exe")) {
            $AdbPath = "$sdk\platform-tools\adb.exe"
        }
    }
}
if (!$AdbPath) { throw 'ADB not found. Specify -AdbPath with the full path to adb.exe.' }
if ($Connect) {
    if ($Serial -and $Serial -ne $Connect) { throw 'Specify one device with -Connect or -Serial.' }
    & $AdbPath connect $Connect
    if ($LASTEXITCODE -ne 0) { throw "ADB connect failed: $Connect" }
    $Serial = $Connect
}
if (!$Serial) {
    $Serial = & $AdbPath get-serialno
    if ($LASTEXITCODE -ne 0 -or !$Serial -or $Serial -eq 'unknown') {
        throw 'Connect the Control Hub first, or specify -Serial from adb devices.'
    }
}
$target = @('-s', $Serial)
$state = & $AdbPath @target get-state
if ($LASTEXITCODE -ne 0 -or $state -ne 'device') {
    throw "Control Hub $Serial is not online. Check the robot Wi-Fi and ADB authorization."
}
$folder = [System.IO.Directory]::CreateDirectory($OutputFolder).FullName
Write-Host "Device $Serial -> $folder"
if ($Watch) { Write-Host 'Waiting for completed CSV files. Ctrl+C to stop.' }
if ($Watch -and $IncludePartial) { throw 'Use -IncludePartial only in a one-time pull after a crash.' }

function Copy-CompletedRobotLogs {
    $files = & $AdbPath @target shell "if [ -d '$remote' ]; then ls -1 '$remote'; fi"
    if ($LASTEXITCODE -ne 0) { throw "Cannot list logs on $Serial" }
    $count = 0
    foreach ($line in $files) {
        $name = $line.Trim()
        if ($name -notmatch '^[0-9]+-(RED|BLUE)(_TUNING)?-[a-f0-9]+\.(csv|part)$') { continue }
        $partial = $name.EndsWith('.part')
        if ($partial -and !$IncludePartial) { continue }
        $file = Join-Path $folder $name
        if (Test-Path -LiteralPath $file) { continue }
        $temp = $file + '.download'
        & $AdbPath @target pull "$remote/$name" $temp
        if ($LASTEXITCODE -ne 0 -or !(Test-Path -LiteralPath $temp)) { throw "Pull failed: $name" }
        if (!$partial) {
            $header = Get-Content -LiteralPath $temp -Encoding UTF8 -TotalCount 1
            $last = Get-Content -LiteralPath $temp -Encoding UTF8 -Tail 1
            if ($header -notlike 'seq,time_ms,unix_ms,dt_ms,mode,phase,*' -or $last -notmatch '^\d+,[^,]*,[^,]*,[^,]*,"[^"]+","STOP",') {
                throw "Incomplete CSV. Inspect $temp"
            }
        }
        [System.IO.File]::Move($temp, $file)
        Write-Host "Saved $file"
        $count++
    }
    if (!$Watch -and !$count) { Write-Host 'No new completed runs. Wait for STOP or use -Watch.' }
}

do {
    try { Copy-CompletedRobotLogs }
    catch {
        if (!$Watch) { throw }
        Write-Warning $_.Exception.Message
    }
    if ($Watch) { Start-Sleep -Seconds 2 }
} while ($Watch)
