# =====================================================
# TERRA LINK - downloads robot logs automatically
# Runs hidden in the background (started by Install_Terra_Link.bat and at every Windows login).
# When the robot's ESP32 is plugged in by USB, it asks the robot for its new runs
# and saves them in  Documents\Terra\logs
# It only uses the USB port for a few seconds, then lets go (so Arduino upload still works).
# v2 (7 Dec 19:30): reads the robot ONCE per plug-in (no re-checks every 30 s), never touches
# the port while Arduino is uploading (esptool running), and restarts itself if this file changes.
# =====================================================
$ErrorActionPreference = 'Stop'

# only one copy may run
$createdNew = $false
$mutex = New-Object System.Threading.Mutex($true, 'Local\TerraLinkV5', [ref]$createdNew)
if (-not $createdNew) { exit }

$Root   = Split-Path -Parent $PSScriptRoot          # ...\Documents\Terra
$LogDir = Join-Path $Root 'logs'
$Status = Join-Path $LogDir 'link_status.txt'
$Baud   = 460800
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null

function Say([string]$msg) {
    $line = '{0}  {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'), $msg
    try { Add-Content -Path $Status -Value $line -Encoding ASCII } catch {}
}

# USB serial ports only (skips Bluetooth COM ports, which can hang)
function Get-UsbPorts {
    $list = @()
    try {
        $devs = Get-CimInstance -ClassName Win32_PnPEntity -Filter "Name LIKE '%(COM%'"
        foreach ($d in $devs) {
            if (($d.PNPDeviceID -like 'USB*') -or ($d.PNPDeviceID -like 'FTDIBUS*')) {
                if ($d.Name -match '\((COM\d+)\)') { $list += $Matches[1] }
            }
        }
    } catch {}
    return ($list | Sort-Object -Unique)
}

# draw the robot's own 30x30 map (no changes to the data) and open it full screen in the browser
function Show-Map([System.Collections.Generic.List[string]]$lines) {
    $cur = $null; $sb = $null; $mapName = $null; $mapB64 = $null
    foreach ($l in $lines) {
        if ($l.StartsWith('@FILE /map')) { $cur = $l.Split(' ')[1]; $sb = New-Object System.Text.StringBuilder }
        elseif ($l.StartsWith('@B ') -and $cur) { [void]$sb.Append($l.Substring(3)) }
        elseif ($l.StartsWith('@END') -and $cur) { $mapName = $cur; $mapB64 = @(); $mapB64 = $sb.ToString(); $cur = $null }
    }
    if (-not $mapName) { return }
    # each @B line is its own base64 block -> decode line by line
    $bytes = New-Object System.Collections.Generic.List[byte]
    $inMap = $false
    foreach ($l in $lines) {
        if ($l -eq "@FILE $mapName" -or $l.StartsWith("@FILE $mapName ")) { $inMap = $true; $bytes.Clear(); continue }
        if ($inMap -and $l.StartsWith('@B ')) { $bytes.AddRange([System.Convert]::FromBase64String($l.Substring(3))) }
        if ($inMap -and $l.StartsWith('@END')) { $inMap = $false }
    }
    if ($bytes.Count -lt 5) { return }
    $n = [int]$bytes[4]
    if ($bytes.Count -lt (5 + $n * $n)) { return }
    $cells = ($bytes.GetRange(5, $n * $n) | ForEach-Object { [string]$_ }) -join ','
    $run = ($mapName -replace '[^0-9]', '')
    $html = @"
<!DOCTYPE html><html><head><meta charset="utf-8"><title>Terra map run $run</title>
<style>html,body{margin:0;height:100%;background:#fff}canvas{display:block;margin:0 auto}</style></head>
<body><canvas id="c"></canvas><script>
var N=$n, cells=[$cells];
function draw(){var c=document.getElementById('c');var s=Math.floor(Math.min(window.innerHeight*0.96,window.innerWidth)/N)*N;
c.width=s;c.height=s;c.style.marginTop=Math.floor((window.innerHeight-s)/2)+'px';var g=c.getContext('2d');var k=s/N;
for(var y=0;y<N;y++)for(var x=0;x<N;x++){var v=cells[y*N+x];g.fillStyle=v==2?'#111':(v==1?'#fff':'#e6e6e6');g.fillRect(x*k,(N-1-y)*k,k,k);}
g.strokeStyle='#999';g.lineWidth=1;for(var i=0;i<=N;i++){g.beginPath();g.moveTo(i*k,0);g.lineTo(i*k,s);g.stroke();g.beginPath();g.moveTo(0,i*k);g.lineTo(s,i*k);g.stroke();}
g.strokeStyle='#0a0';g.lineWidth=3;g.strokeRect(1,s-3*k,3*k-1,3*k-1);}
window.onresize=draw;draw();
</script></body></html>
"@
    $file = Join-Path $LogDir ("map_run{0}.html" -f $run)
    [System.IO.File]::WriteAllText($file, $html)
    try { Start-Process $file } catch {}
    Say "map of run $run opened: $file"
}

# returns 'busy' (try again later), 'nothere' (not a Terra v5), or 'ok'
function Pull-Logs([string]$port, [int]$knockSeconds) {
    $sp = New-Object System.IO.Ports.SerialPort $port, $Baud, 'None', 8, 'One'
    $sp.DtrEnable = $false
    $sp.RtsEnable = $false
    $sp.ReadTimeout = 400
    $sp.WriteTimeout = 1000
    $sp.NewLine = "`n"
    $sp.Encoding = [System.Text.Encoding]::ASCII
    try { $sp.Open() } catch { return 'busy' }

    $lines = New-Object System.Collections.Generic.List[string]
    $result = 'nothere'
    try {
        Start-Sleep -Milliseconds 300
        $sp.DiscardInBuffer()
        # 1) knock until the robot answers @HELLO (it may be rebooting, so up to 12 s)
        $hello = $false
        $deadline = (Get-Date).AddSeconds($knockSeconds)
        $lastAsk = (Get-Date).AddSeconds(-5)
        while (-not $hello -and (Get-Date) -lt $deadline) {
            if (((Get-Date) - $lastAsk).TotalMilliseconds -gt 800) {
                try { $sp.Write("X`n") } catch {}
                $lastAsk = Get-Date
            }
            try {
                $l = $sp.ReadLine().Trim()
                if ($l.StartsWith('@HELLO')) { $hello = $true; $lines.Add($l) }
            } catch {}   # timeout = nothing yet
        }
        if (-not $hello) { return 'nothere' }

        # 2) read everything until @DONE (stop if nothing arrives for 6 s)
        $sp.ReadTimeout = 6000
        $done = $false
        $lastRun = 0
        while (-not $done) {
            try {
                $l = $sp.ReadLine().Trim()
            } catch { break }   # 6 s silence or unplugged
            if ($l.StartsWith('@')) {
                $lines.Add($l)
                if ($l.StartsWith('@DONE')) {
                    $done = $true
                    if ($l -match 'last=(\d+)') { $lastRun = [int]$Matches[1] }
                }
            } elseif ($l.StartsWith('EVT') -or $l.StartsWith('LOG') -or $l.StartsWith('TERRA') -or $l.StartsWith('MPU') -or $l.StartsWith('F:') -or $l.StartsWith('SENSOR')) {
                $lines.Add('#' + $l)
            }
        }

        $files = ($lines | Where-Object { $_.StartsWith('@FILE') }).Count
        if ($done -and $files -eq 0) { return 'nothing' }   # robot is fine, no new runs

        # 3) save the dump
        $stamp = Get-Date -Format 'yyyyMMdd_HHmmss'
        $name = if ($done) { "dump_$stamp.txt" } else { "dump_${stamp}_INCOMPLETE.txt" }
        $file = Join-Path $LogDir $name
        [System.IO.File]::WriteAllLines($file, $lines)

        # 4) tell the robot it can mark these runs as downloaded
        if ($done -and $lastRun -gt 0) {
            try { $sp.Write("A $lastRun`n"); Start-Sleep -Milliseconds 300 } catch {}
        }
        Say ("{0}: saved {1} ({2} files, last run {3}{4})" -f $port, $name, $files, $lastRun, $(if ($done) { '' } else { ', INCOMPLETE' }))
        try { Show-Map $lines } catch { Say ("map view error: " + $_.Exception.Message) }
        $result = 'ok'
    } finally {
        try { $sp.Close() } catch {}
        $sp.Dispose()
    }
    return $result
}

$MyFile = $PSCommandPath
$MyStamp = (Get-Item $MyFile).LastWriteTimeUtc
function Uploading {
    try { return [bool](Get-Process -Name 'esptool*' -ErrorAction SilentlyContinue) } catch { return $false }
}
Say 'Terra Link v2 started, waiting for the robot on USB (reads it once per plug-in)'
# port -> @{ next = time to check again; known = $true if a Terra answered before }
$ports_state = @{}
while ($true) {
    # this file was updated -> start the new version and stop this one
    try {
        if ((Get-Item $MyFile).LastWriteTimeUtc -ne $MyStamp) {
            Say 'Terra Link updated - restarting'
            $mutex.ReleaseMutex(); $mutex.Dispose()
            Start-Process powershell.exe -WindowStyle Hidden -ArgumentList @('-NoProfile','-ExecutionPolicy','Bypass','-WindowStyle','Hidden','-File',"`"$MyFile`"")
            exit
        }
    } catch {}
    # Arduino is uploading -> keep away from the port
    if (Uploading) { Start-Sleep -Seconds 3; continue }
    $ports = @(Get-UsbPorts)
    foreach ($k in @($ports_state.Keys)) {
        if ($ports -notcontains $k) { $ports_state.Remove($k); Say "$k unplugged" }
    }
    foreach ($p in $ports) {
        $st = $ports_state[$p]
        if ($st -ne $null -and (Get-Date) -lt $st.next) { continue }
        $first = ($st -eq $null)
        # first contact: wait up to 12 s (robot may be booting). Later checks: quick 3 s knock.
        $knock = if ($first) { 12 } else { 3 }
        if (Uploading) { break }
        $r = 'busy'
        try { $r = Pull-Logs $p $knock } catch { Say ("{0}: error {1}" -f $p, $_.Exception.Message); $r = 'nothere' }
        switch ($r) {
            'busy'    { $ports_state[$p] = @{ next = (Get-Date).AddSeconds(5);  known = ($st -ne $null -and $st.known) } }
            'ok'      { $ports_state[$p] = @{ next = (Get-Date).AddDays(1); known = $true } }       # done until unplugged
            'nothing' { $ports_state[$p] = @{ next = (Get-Date).AddDays(1); known = $true }
                        if ($first) { Say "$p robot connected, no new runs" } }
            default   { $ports_state[$p] = @{ next = (Get-Date).AddSeconds(120); known = ($st -ne $null -and $st.known) }
                        if ($first) { Say "$p plugged in, no Terra v5 answered yet (old code, or robot running) - will keep checking" } }
        }
    }
    Start-Sleep -Seconds 3
}
