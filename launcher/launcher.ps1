# omni-robot launcher: the sim on this PC (design.md 2). Start runs the robot's whole software (the firmware in the loop,
# ROS 2 in WSL) on the arm robot as cad/v17 draws it (simulation/v13 final) in our home (simulation/v11 sil/home.py) on
# its saved map, and opens the dashboard (the operator console, http://localhost:8080) in the browser, the 3D view and
# the robot's face. Two choices: the busy house (v13's dynamic.py: people walking, things set down and taken away,
# inner doors shut and reopened) and the toys on the floor. Everything else is under More: the 3D view's cameras, the
# face, the voice server, AI control, the Pi's cameras, CAD, firmware, setup, tests, and the old launcher with every
# step, world and study (launcher_full.ps1). The choices are kept in logs\controller.json (the 3D view and the face read
# it). Open it with Launcher.cmd (double-click). Dec 5: cut down from ~40 controls to these.

Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing
[System.Windows.Forms.Application]::EnableVisualStyles()

$Repo = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$Py = Join-Path $env:USERPROFILE ".venvs\omni-robot-sim\Scripts\python.exe"
$Wsl = "C:\Windows\System32\wsl.exe"
$Distro = "Ubuntu-24.04"
$OmniSh = "/mnt/c/Dropbox/Personal Projects/Robotics/omni-robot/ros/omni.sh"
$Bash = "C:\Program Files\Git\bin\bash.exe"           # Git for Windows: the Pi scripts (ssh, tar) are bash
$Logs = Join-Path $Repo "logs"
New-Item -ItemType Directory -Force $Logs | Out-Null
$SettingsFile = Join-Path $Logs "controller.json"
$Api = "http://localhost:8080"
$SimPort, $ViewPort, $FacePort = 9873, 9872, 9883
$script:Jobs = @{}              # name -> System.Diagnostics.Process
$script:LogJob = ""             # the job whose log is shown ("" = the running step's, from the console)
$script:OpenWhenUp = 0          # seconds left to wait for the console before opening the browser
$script:Busy = $false           # a poll is running (a slow answer never stacks them)

# -- the settings (remembered) ----------------------------------------------------------------------------------
# v 2 (Dec 5): the busy house and the toys by default; an older file keeps only its 3D view and face
$S = @{ v = 2; busy = $true; toys = $true; view = "follow"; face = @{ size = "normal"; mute = $false; hidden = $false } }
if (Test-Path $SettingsFile) {
    try {
        $j = Get-Content -Raw $SettingsFile | ConvertFrom-Json
        if ($j.view) { $S.view = $j.view }
        if ($j.face) { foreach ($k in "size", "mute", "hidden") { if ($null -ne $j.face.$k) { $S.face[$k] = $j.face.$k } } }
        if ($j.v -eq 2) { foreach ($k in "busy", "toys") { if ($null -ne $j.$k) { $S[$k] = [bool]$j.$k } } }
    } catch { }
}
function Save-Settings {
    $json = ConvertTo-Json -Depth 4 $S
    [System.IO.File]::WriteAllText($SettingsFile, $json, (New-Object System.Text.UTF8Encoding $false))   # no BOM (Python reads it)
}
function Clutter { if ($S.toys) { return "toys" } else { return "off" } }

# -- talking to the sim ------------------------------------------------------------------------------------------
function Test-Port([int]$Port, [int]$Ms = 150) {
    $c = New-Object System.Net.Sockets.TcpClient
    try {
        $ar = $c.BeginConnect("127.0.0.1", $Port, $null, $null)
        if (-not $ar.AsyncWaitHandle.WaitOne($Ms)) { return $false }
        $c.EndConnect($ar); return $true
    } catch { return $false } finally { $c.Close() }
}

function Invoke-Http([string]$Method, [string]$Path, $Body = $null) {
    # the console's supervisor (omni_console/supervisor.py): /api/state, /api/start, /api/stop, /api/log
    try {
        $req = [System.Net.HttpWebRequest]::Create("$Api$Path")
        $req.Method = $Method; $req.Proxy = $null; $req.Timeout = 3000
        if ($null -ne $Body) {
            $b = [System.Text.Encoding]::UTF8.GetBytes((ConvertTo-Json -Depth 4 -Compress $Body))
            $req.ContentType = "application/json"; $req.ContentLength = $b.Length
            $st = $req.GetRequestStream(); $st.Write($b, 0, $b.Length); $st.Close()
        }
        $resp = $req.GetResponse()
        $r = New-Object System.IO.StreamReader($resp.GetResponseStream())
        $text = $r.ReadToEnd(); $resp.Close()
        return ($text | ConvertFrom-Json)
    } catch [System.Net.WebException] {
        if ($_.Exception.Response) {
            $r = New-Object System.IO.StreamReader($_.Exception.Response.GetResponseStream())
            try { return ($r.ReadToEnd() | ConvertFrom-Json) } catch { return $null }
        }
        return $null
    } catch { return $null }
}

function Invoke-Sim($Obj) {
    # the bridge's control port (sim_world.ControlPort): one JSON line each way
    $c = New-Object System.Net.Sockets.TcpClient
    try {
        $ar = $c.BeginConnect("127.0.0.1", $SimPort, $null, $null)
        if (-not $ar.AsyncWaitHandle.WaitOne(200)) { return $null }
        $c.EndConnect($ar)
        $s = $c.GetStream(); $s.ReadTimeout = 1500
        $b = [System.Text.Encoding]::UTF8.GetBytes((ConvertTo-Json -Depth 3 -Compress $Obj) + "`n")
        $s.Write($b, 0, $b.Length)
        $line = (New-Object System.IO.StreamReader($s)).ReadLine()
        if ($line) { return ($line | ConvertFrom-Json) }
        return $null
    } catch { return $null } finally { $c.Close() }
}

function Send-Udp([int]$Port, $Obj) {
    $u = New-Object System.Net.Sockets.UdpClient
    try {
        $b = [System.Text.Encoding]::UTF8.GetBytes((ConvertTo-Json -Depth 3 -Compress $Obj))
        [void]$u.Send($b, $b.Length, "127.0.0.1", $Port)
    } catch { } finally { $u.Close() }
}

function Start-Job2([string]$Name, [string]$CmdLine) {
    # cmd /c "<command> > log 2>&1", hidden
    $log = Join-Path $Logs "$Name.log"
    "== $(Get-Date -Format 'HH:mm:ss') $CmdLine`r`n" | Set-Content -Encoding utf8 $log
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = "C:\Windows\System32\cmd.exe"
    $psi.Arguments = "/c `"$CmdLine >> `"$log`" 2>&1`""
    $psi.WorkingDirectory = $Repo
    $psi.CreateNoWindow = $true
    $psi.UseShellExecute = $false
    $script:Jobs[$Name] = [System.Diagnostics.Process]::Start($psi)
    Update-LogList
}
function Start-Py([string]$Name, [string]$Dir, [string]$PyArgs) { Start-Job2 $Name "cd /d `"$Repo\$Dir`" && `"$Py`" -u $PyArgs" }
function Start-Pi([string]$Name, [string]$Cmd) {
    # a script of the repo through Git's bash, from the repo folder, hidden, logged like the other jobs
    if (-not (Test-Path $Bash)) { Set-Note "Missing $Bash (Git for Windows)"; return }
    Start-Job2 $Name "cd /d `"$Repo`" && `"$Bash`" -c `"$Cmd`""
}
function Job-Running([string]$Name) { return ($script:Jobs[$Name] -and -not $script:Jobs[$Name].HasExited) }

# -- the sim on, off, again ----------------------------------------------------------------------------------------
function Step-Args {
    # the arm step (supervisor.SIM_STEPS, ros/omni.sh arm): the final robot in our home on its saved map (home_loc: the
    # doors and zones the racing line and the localization monitor need; the dashboard's "New map + explore" maps from
    # scratch), the 3D view, real time, the firmware in the loop
    $map = $(if (Test-Path (Join-Path $Repo "ros\maps\home_loc.posegraph")) { "home_loc" } else { "home" })
    return [ordered]@{ robot = "final"; busy = [bool]$S.busy; world = "home"; map = $map; clutter = (Clutter)
                       person = $false; kid = $false; terrain = $false; props = $false
                       vio = $false                                     # design.md 4.15: the stereo VIO pair (off: no cameras yet)
                       detect = "auto"                                  # design.md 4.16: YOLO on the D435 (the Objects page)
                       viewer = $true; foxglove = $false; fast = $true; firmware = $true }
}

function Start-Sim {
    Save-Settings
    if (Test-Port 8080) {                                  # the console runs: it restarts the step with these options
        $r = Invoke-Http "POST" "/api/start" @{ step = "arm"; args = (Step-Args) }
        if ($r -and $r.ok) { Set-Note "Restarting: $($r.message)" } else { Set-Note "The console refused: $($r.message)" }
        return
    }
    $opts = ((Step-Args).GetEnumerator() | ForEach-Object { "$($_.Key):=$(([string]$_.Value).ToLower())" }) -join " "
    Start-Job2 "sim" "`"$Wsl`" -d $Distro -- bash `"$OmniSh`" console --autostart arm $opts"
    $script:OpenWhenUp = 240                                # the browser opens once the console answers
    Set-Note "Starting: syncing and building in WSL, then the sim (about a minute); the dashboard opens by itself"
}

function Stop-Sim {
    if (Test-Port 8080) { [void](Invoke-Http "POST" "/api/stop" @{}) }
    Start-Job2 "stop" "`"$Wsl`" -d $Distro -- bash `"$OmniSh`" stop-console"
    $script:OpenWhenUp = 0
    Set-Note "Stopping the sim and the robot's software"
}

function Open-Dashboard { Start-Process "$Api/?drive=1#manual" }

# -- the window ---------------------------------------------------------------------------------------------------
$tt = New-Object System.Windows.Forms.ToolTip
$form = New-Object System.Windows.Forms.Form
$form.Text = "omni-robot sim"
$form.Size = New-Object System.Drawing.Size(560, 330)
$form.StartPosition = "CenterScreen"
$form.Font = New-Object System.Drawing.Font("Segoe UI", 10)

$root = New-Object System.Windows.Forms.FlowLayoutPanel
$root.Dock = "Fill"; $root.FlowDirection = "TopDown"; $root.WrapContents = $false; $root.AutoScroll = $true
$root.Padding = New-Object System.Windows.Forms.Padding(12)
$form.Controls.Add($root)

function New-Row {
    $f = New-Object System.Windows.Forms.FlowLayoutPanel
    $f.AutoSize = $true; $f.WrapContents = $false; $f.Margin = New-Object System.Windows.Forms.Padding(0, 2, 0, 2)
    $root.Controls.Add($f)
    return $f
}
function Add-Button($Panel, [string]$Text, [scriptblock]$Do, [string]$Tip = "", [int]$W = 120, [int]$H = 36) {
    $b = New-Object System.Windows.Forms.Button
    $b.Text = $Text; $b.Width = $W; $b.Height = $H
    $b.Add_Click($Do)
    if ($Tip) { $tt.SetToolTip($b, $Tip) }
    $Panel.Controls.Add($b)
    return $b
}
function Add-Check($Panel, [string]$Text, [bool]$On, [string]$Tip = "") {
    $c = New-Object System.Windows.Forms.CheckBox
    $c.Text = $Text; $c.Checked = $On; $c.AutoSize = $true; $c.Margin = New-Object System.Windows.Forms.Padding(4, 6, 14, 2)
    if ($Tip) { $tt.SetToolTip($c, $Tip) }
    $Panel.Controls.Add($c)
    return $c
}
function Add-Label([string]$Text, [bool]$Bold = $false, [bool]$Dim = $false) {
    $l = New-Object System.Windows.Forms.Label
    $l.Text = $Text; $l.AutoSize = $true; $l.MaximumSize = New-Object System.Drawing.Size(510, 0)
    $l.Margin = New-Object System.Windows.Forms.Padding(3, 6, 3, 0)
    if ($Bold) { $l.Font = New-Object System.Drawing.Font("Segoe UI", 10.5, [System.Drawing.FontStyle]::Bold) }
    if ($Dim) { $l.ForeColor = [System.Drawing.Color]::DimGray }
    $root.Controls.Add($l)
    return $l
}

# 1. Start, Stop, the dashboard
$r1 = New-Row
$bStart = Add-Button $r1 "Start" { Start-Sim } "The arm robot (as cad/v17 draws it) in our home on its saved map: the robot's software in WSL, the firmware in the loop, real time. Opens the dashboard, the 3D view and the face. While it runs: restarts it with the choices below" 110
$bStart.BackColor = [System.Drawing.Color]::PaleGreen
$bStop = Add-Button $r1 "Stop" { Stop-Sim } "Stops the sim, the robot's software and the dashboard" 90
$bStop.BackColor = [System.Drawing.Color]::MistyRose
$bDash = Add-Button $r1 "Open dashboard" { Open-Dashboard } "The operator console in the browser: every mode (Go To, Explore, Tidy, Patrol, Follow, missions), the map, driving, the status" 150
$bMore = Add-Button $r1 "More..." { $menu.Show($bMore, 0, $bMore.Height) } "The 3D view's cameras, the face, the voice server, AI control, the Pi's cameras, CAD, firmware, setup, tests, and the old launcher (every step, world and study)" 90

# 2. the two choices
$r2 = New-Row
$cbBusy = Add-Check $r2 "Busy house" ([bool]$S.busy) "Two people walking room to room, things set down at random spots and taken away (~every 45 s, up to 3), inner doors shut and reopened (~every 70 s, up to 2). A change restarts a running sim"
$cbToys = Add-Check $r2 "Toys on the floor" ([bool]$S.toys) "Small toys for Tidy (they change live)"
$cbBusy.Add_CheckedChanged({ $S.busy = $cbBusy.Checked; Save-Settings; if (Test-Port 8080) { Set-Note "Restarting for the busy house"; Start-Sim } })
$cbToys.Add_CheckedChanged({ $S.toys = $cbToys.Checked; Save-Settings; Push-World })

# 3. the state, the dashboard's address, a note, the log
$lblState = Add-Label "" $true
$lnk = New-Object System.Windows.Forms.LinkLabel
$lnk.Text = "Dashboard: $Api"; $lnk.AutoSize = $true
$lnk.LinkArea = New-Object System.Windows.Forms.LinkArea(11, $Api.Length)
$lnk.Margin = New-Object System.Windows.Forms.Padding(3, 4, 3, 0)
$lnk.Add_LinkClicked({ Open-Dashboard })
$root.Controls.Add($lnk)
$lblNote = Add-Label "" $false $true
function Set-Note([string]$t) { $lblNote.Text = $t }
$lblVoice = Add-Label "" $true $false      # the voice server for the robot: up, and whether the robot reached it
$lblVoice.Visible = $false
$r3 = New-Row
$cbLog = Add-Check $r3 "Show log" $false "The running step's log (or a More job's)"
$cbLogJob = New-Object System.Windows.Forms.ComboBox
$cbLogJob.DropDownStyle = "DropDownList"; $cbLogJob.Width = 200; $cbLogJob.Margin = New-Object System.Windows.Forms.Padding(3, 4, 3, 3)
[void]$cbLogJob.Items.Add("the sim (running step)"); $cbLogJob.SelectedIndex = 0
$cbLogJob.Add_SelectedIndexChanged({ $script:LogJob = $(if ($cbLogJob.SelectedIndex -le 0) { "" } else { $cbLogJob.SelectedItem }) })
$r3.Controls.Add($cbLogJob)
$tbLog = New-Object System.Windows.Forms.TextBox
$tbLog.Multiline = $true; $tbLog.ReadOnly = $true; $tbLog.ScrollBars = "Vertical"; $tbLog.WordWrap = $false
$tbLog.Font = New-Object System.Drawing.Font("Consolas", 8.5); $tbLog.Size = New-Object System.Drawing.Size(510, 260); $tbLog.Visible = $false
$root.Controls.Add($tbLog)
$cbLog.Add_CheckedChanged({ $tbLog.Visible = $cbLog.Checked; $form.Height = $(if ($cbLog.Checked) { 620 } else { 330 }) })
function Update-LogList {
    foreach ($k in $script:Jobs.Keys) { if (-not $cbLogJob.Items.Contains($k)) { [void]$cbLogJob.Items.Add($k) } }
}

# -- More... ------------------------------------------------------------------------------------------------------
$menu = New-Object System.Windows.Forms.ContextMenuStrip
function Add-Item($Parent, [string]$Text, [scriptblock]$Do) {
    $it = New-Object System.Windows.Forms.ToolStripMenuItem($Text)
    if ($Do) { $it.Add_Click($Do) }
    if ($Parent -is [System.Windows.Forms.ContextMenuStrip]) { [void]$Parent.Items.Add($it) } else { [void]$Parent.DropDownItems.Add($it) }
    return $it
}
function Add-Sep($Parent) {
    $s = New-Object System.Windows.Forms.ToolStripSeparator
    if ($Parent -is [System.Windows.Forms.ContextMenuStrip]) { [void]$Parent.Items.Add($s) } else { [void]$Parent.DropDownItems.Add($s) }
}

# the 3D view (ros/tools/mujoco_view.py, UDP 9872)
$mView = Add-Item $menu "3D view" $null
foreach ($v in @(@("Follow (orbiting behind the robot)", "follow"), @("Chase (low behind, turning with it)", "chase"),
                 @("Free (drag to orbit, right-drag to pan, scroll)", "free"), @("Top (the whole house)", "top"),
                 @("The robot's camera", "robot"))) {
    $it = Add-Item $mView $v[0] { param($sender) $S.view = $sender.Tag; Save-Settings; Send-Udp $ViewPort @{ view = $sender.Tag } }
    $it.Tag = $v[1]
}
Add-Sep $mView
[void](Add-Item $mView "Reopen the 3D view" { Start-Py "view" "ros\tools" "mujoco_view.py" })

# the face (omni_face display.py, UDP 9883) and the voice server
function Push-Face { Save-Settings; Send-Udp $FacePort @{ size = $S.face.size; mute = [bool]$S.face.mute; hidden = [bool]$S.face.hidden } }
$mFace = Add-Item $menu "Face and voice" $null
$miMute = Add-Item $mFace "Mute" { $S.face.mute = -not $S.face.mute; $miMute.Checked = $S.face.mute; Push-Face }
$miMute.Checked = [bool]$S.face.mute
$miHide = Add-Item $mFace "Hide the face window" { $S.face.hidden = -not $S.face.hidden; $miHide.Checked = $S.face.hidden; Push-Face }
$miHide.Checked = [bool]$S.face.hidden
$mSize = Add-Item $mFace "Size" $null
foreach ($z in "small", "normal", "large") {
    $it = Add-Item $mSize $z { param($sender) $S.face.size = $sender.Tag; foreach ($o in $mSize.DropDownItems) { $o.Checked = ($o.Tag -eq $S.face.size) }; Push-Face }
    $it.Tag = $z; $it.Checked = ($z -eq $S.face.size)
}
[void](Add-Item $mFace "Reopen the face" { Start-Py "face" "ros\tools" "face_view.py" })
[void](Add-Item $mFace "Face demo (no robot)" { Start-Py "face_demo" "ros\tools" "face_view.py --demo" })
Add-Sep $mFace
$miVoice = Add-Item $mFace "Voice server for the robot" { Start-VoiceServer }
function Start-VoiceServer {
    # the PC's voice service for the robot computer (omni_face README; rpi.md): one copy, bound to the LAN
    $vpy = Join-Path $env:USERPROFILE ".venvs\omni-voice\Scripts\python.exe"
    if (-not (Test-Path $vpy)) { Set-Note "Missing the voice venv ($vpy)"; return }
    Set-Note "Voice server: stopping any old copy, then starting (a few seconds)..."
    [System.Windows.Forms.Application]::DoEvents()
    Get-CimInstance Win32_Process -Filter "Name like 'python%'" | Where-Object { $_.CommandLine -match 'omni_face.voice_server|voice_cb_worker' } |
        ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }
    Start-Job2 "voice_server" "set OMNI_VOICE_BIND=0.0.0.0&& cd /d `"$Repo\ros\src\omni_face`" && `"$vpy`" -u -m omni_face.voice_server"
    $script:VoiceSince = Get-Date
    if (-not $script:VoiceFw) { $script:VoiceFw = [bool](Get-NetFirewallRule -DisplayName "omni voice server" -ErrorAction SilentlyContinue) }
    if (-not $script:VoiceFw) {
        # once: let the robot (the home network) reach port 9884; Windows asks for an administrator
        Start-Process powershell.exe -Verb RunAs -ArgumentList '-NoProfile -Command "New-NetFirewallRule -DisplayName ''omni voice server'' -Direction Inbound -Protocol TCP -LocalPort 9884 -RemoteAddress 192.168.1.0/24 -Action Allow"'
        Set-Note "Voice server starting for the robot; allow the firewall rule in the Windows prompt (once)"
    } else { Set-Note "Voice server starting (port 9884); the first line takes ~40 s (the voice loads)" }
}
function Update-Voice {
    # every 3 s: the service's /health says it is up, its LAN address and who asked it lately (voice_server.py,
    # Dec 5): the line under the buttons says "ON" and, once the robot's display asks, "robot connected"
    $script:VoiceTick = ($script:VoiceTick + 1) % 3
    if ($script:VoiceTick -ne 0) { return }
    $h = $null
    if (Test-Port 9884) { try { $h = Invoke-RestMethod -Uri "http://127.0.0.1:9884/health" -TimeoutSec 2 } catch { $h = $null } }
    $starting = (-not $h) -and $script:VoiceSince -and ((Get-Date) - $script:VoiceSince).TotalSeconds -lt 90
    $robot = $null
    if ($h -and $h.clients) { $robot = @($h.clients | Where-Object { $_.age_s -lt 30 }) | Select-Object -First 1 }
    $line = ""; $col = [System.Drawing.Color]::DimGray
    if ($h -and $robot) {
        $txt = "Voice server for the robot: ON, robot connected"
        $line = "Voice server ON at $($h.url): robot connected ($($robot.ip))"; $col = [System.Drawing.Color]::ForestGreen
    } elseif ($h) {
        $txt = "Voice server for the robot: ON (no robot yet)"
        $line = "Voice server ON at $($h.url): waiting for the robot (it finds the PC by itself within a few seconds)"; $col = [System.Drawing.Color]::DarkOrange
    } elseif ($starting) {
        $txt = "Voice server for the robot: starting..."; $line = "Voice server starting (the voices load, up to a minute)..."
    } else { $txt = "Voice server for the robot" }
    if ($miVoice.Text -ne $txt) { $miVoice.Text = $txt }
    if ($lblVoice.Text -ne $line) { $lblVoice.Text = $line; $lblVoice.ForeColor = $col; $lblVoice.Visible = [bool]$line }
    if ($h -and -not $script:VoiceWasUp -and $script:VoiceSince) { Set-Note "Voice server is up: $($h.url), $(@($h.voices).Count) voices" }
    if ($robot -and -not $script:VoiceRobot) { Set-Note "The robot connected to the voice server ($($robot.ip))"; [System.Media.SystemSounds]::Asterisk.Play() }
    $script:VoiceWasUp = [bool]$h; $script:VoiceRobot = [bool]$robot
}

# AI control (omni_mcp, ros/tools/omni_mcp/README.md)
function Start-Ai([string]$Target) {
    Start-Process cmd.exe -ArgumentList "/k", "`"$Repo\ros\tools\ai_robot.cmd`" $Target" -WorkingDirectory $Repo
    Set-Note "AI control: a window checks the robot ($Target), then opens Claude Code with its tools; close it to stop"
}
$mAi = Add-Item $menu "AI control (Claude Code)" $null
[void](Add-Item $mAi "AI on the sim" { Start-Ai "sim" })
[void](Add-Item $mAi "AI on the robot (the Pi)" { Start-Ai "pi" })
[void](Add-Item $mAi "Voice brain (answers what the robot hears)" { Start-Process cmd.exe -ArgumentList "/k", "`"$Repo\ros\tools\voice_brain.cmd`"" -WorkingDirectory $Repo; Set-Note "Voice brain: leave its window open; needs the voice server and Face > Voice commands on" })

# the cameras on the Pi (rpi.md): the D435 and the Arducam on omni-cam
$mPi = Add-Item $menu "Cameras on the Pi" $null
[void](Add-Item $mPi "Ball view: Arducam" { Start-Pi "ball_view" "bash characterization/ball_view/bv.sh picam"; Set-Note "Ball view (Arducam) starting on the Pi: the page opens in the browser" })
[void](Add-Item $mPi "Ball view: RealSense" { Start-Pi "ball_view" "bash characterization/ball_view/bv.sh realsense"; Set-Note "Ball view (RealSense) starting on the Pi: the page opens in the browser" })
[void](Add-Item $mPi "Ball view page" { Start-Process "http://omni-cam.local:8085/" })
[void](Add-Item $mPi "Stop the ball view" { Start-Pi "ball_view_stop" "bash characterization/ball_view/bv.sh stop"; Set-Note "Stopping the ball view on the Pi" })
[void](Add-Item $mPi "Get its saved settings" { Start-Pi "ball_view_fetch" "bash characterization/ball_view/bv.sh fetch"; Set-Note "Copying the ball view's saved settings from the Pi (log ball_view_fetch)" })
[void](Add-Item $mPi "Does the Pi see the D435?" { Start-Pi "pi_usb" "bash characterization/realsense/rs_pi.sh usb"; Set-Note "Checking the Pi's USB: log pi_usb (Show log)" })
[void](Add-Item $mPi "D435 check on the Pi (~2 min)" { Start-Pi "pi_check" "bash characterization/realsense/rs_pi.sh check --seconds 10"; Set-Note "Checking the D435 on the Pi: log pi_check (Show log)" })
[void](Add-Item $mPi "RealSense bench..." {
    Start-Process "C:\Windows\System32\WindowsPowerShell\v1.0\powershell.exe" -ArgumentList "-NoProfile", "-ExecutionPolicy", "Bypass", "-WindowStyle", "Hidden", "-File", "`"$Repo\characterization\realsense\realsense_launcher.ps1`"" })
Add-Sep $menu

# the rest
$cad = Add-Item $menu "CAD (v17, the robot in development)" $null
[void](Add-Item $cad "README (what to reprint)" { Start-Process "$Repo\cad\v17\README.md" })
[void](Add-Item $cad "v17 folder" { Start-Process explorer.exe "`"$Repo\cad\v17`"" })
[void](Add-Item $cad "v16 print files (the printed first floor)" { Start-Process explorer.exe "`"$Repo\cad\v16\print_files`"" })
[void](Add-Item $cad "v10 robot in SolidWorks (the sim's arm model)" { Start-Process "$Repo\cad\v10 human editable\V10H_robot.SLDASM" })
$fw = Add-Item $menu "Firmware" $null
[void](Add-Item $fw "Build for the Teensy" { Start-Job2 "fw_build" "cd /d `"$Repo\firmware`" && `"$env:USERPROFILE\.platformio\penv\Scripts\pio.exe`" run -e arm" })
[void](Add-Item $fw "Pin map" { Start-Process "$Repo\firmware\PINS.md" })
$setup = Add-Item $menu "Setup (once per PC)" $null
[void](Add-Item $setup "Fetch the house's textures" { Start-Py "house_fetch" "simulation\v11 sil" "house_scene.py fetch" })
[void](Add-Item $setup "Fetch the arm's meshes" { Start-Py "arm_fetch" "simulation\v11 sil" "arm_so101.py fetch" })
[void](Add-Item $setup "Build ROS" { Start-Job2 "ros_build" "`"$Wsl`" -d $Distro -- bash `"$OmniSh`" build" })
[void](Add-Item $menu "Tests (v11 sim)" { Start-Py "tests_v11" "simulation\v11 sil" "-m pytest -q -p no:cacheprovider" })
[void](Add-Item $menu "WSL terminal" { Start-Process $Wsl -ArgumentList "-d", $Distro, "--cd", "~" })
[void](Add-Item $menu "design.md" { Start-Process "$Repo\design.md" })
[void](Add-Item $menu "Repo folder" { Start-Process explorer.exe "`"$Repo`"" })
Add-Sep $menu
[void](Add-Item $menu "Every step, world and study (the old launcher)" {
    Start-Process "C:\Windows\System32\WindowsPowerShell\v1.0\powershell.exe" -ArgumentList "-NoProfile", "-ExecutionPolicy", "Bypass", "-WindowStyle", "Hidden", "-File", "`"$Repo\launcher\launcher_full.ps1`"" })

# -- the state, every second -------------------------------------------------------------------------------------
function Push-World {
    # the toys live, if the sim runs (else they apply at Start)
    $r = Invoke-Sim @{ clutter = (Clutter) }
    if ($r -and $r.message) { Set-Note $r.message } elseif (-not $r) { Set-Note "Applies at Start" }
}

function Format-Time([double]$s) {
    $t = [TimeSpan]::FromSeconds([math]::Floor($s))
    if ($t.TotalHours -ge 1) { return $t.ToString("h\:mm\:ss") } else { return $t.ToString("m\:ss") }
}

function Poll {
    if ($script:Busy) { return }
    $script:Busy = $true
    try {
        Update-Voice
        $supUp = Test-Port 8080
        $cur = $null
        if ($supUp) { $st = Invoke-Http "GET" "/api/state"; if ($st) { $cur = $st.current } }
        $sim = $null
        if ($supUp -and $cur -and $cur.state -eq "running") { $sim = Invoke-Sim @{ get = 1 } }
        if ($sim -and $sim.world -and $sim.world.clutter -ne (Clutter)) { Push-World }   # a restart, a reconnect
        if ($sim) {
            $rtf = $(if ($null -ne $sim.rtf) { "{0:0.00}x real time" -f $sim.rtf } else { "measuring speed" })
            $lblState.Text = "Running | $rtf | sim time $(Format-Time $sim.t)"
            $lblState.ForeColor = [System.Drawing.Color]::DarkGreen
        } elseif ($cur -and $cur.state -in "starting", "running") {
            $lblState.Text = "Starting: the robot's software and the sim come up"
            $lblState.ForeColor = [System.Drawing.Color]::DarkGoldenrod
        } elseif ($cur -and $cur.state -eq "exited") {
            $lblState.Text = "The sim stopped (exit $($cur.code)): Show log, then Start"
            $lblState.ForeColor = [System.Drawing.Color]::Firebrick
        } elseif ($supUp) {
            $lblState.Text = "The dashboard runs, no sim: press Start"
            $lblState.ForeColor = [System.Drawing.Color]::DarkGoldenrod
        } elseif (Job-Running "sim") {
            $lblState.Text = "Starting: syncing and building in WSL"
            $lblState.ForeColor = [System.Drawing.Color]::DarkGoldenrod
        } else {
            $lblState.Text = "Stopped. Press Start."
            $lblState.ForeColor = [System.Drawing.Color]::DimGray
        }
        $bStart.Text = $(if ($supUp) { "Restart" } else { "Start" })
        $bStart.Enabled = -not ((Job-Running "sim") -and -not $supUp)
        $bDash.Enabled = $supUp
        if ($script:OpenWhenUp -gt 0) {
            $script:OpenWhenUp--
            if ($supUp) { $script:OpenWhenUp = 0; Open-Dashboard }
        }
        if ($tbLog.Visible) { Show-Log $supUp }
    } finally { $script:Busy = $false }
}

function Show-Log([bool]$SupUp) {
    $text = ""
    if ($script:LogJob -eq "" -and $SupUp) {
        $r = Invoke-Http "GET" "/api/log?n=80"
        if ($r -and $r.lines) { $text = ($r.lines -join "`r`n") }
    }
    if (-not $text) {
        $name = $(if ($script:LogJob) { $script:LogJob } else { "sim" })
        $log = Join-Path $Logs "$name.log"
        if (Test-Path $log) {
            try {
                $fs = [System.IO.File]::Open($log, 'Open', 'Read', 'ReadWrite')
                $sr = New-Object System.IO.StreamReader($fs); $all = $sr.ReadToEnd(); $sr.Close()
                $text = (($all -split "`r?`n") | Select-Object -Last 80) -join "`r`n"
            } catch { }
        }
    }
    $text = [regex]::Replace($text, "\x1b\[[0-9;]*m", "")
    if ($tbLog.Text -ne $text) { $tbLog.Text = $text; $tbLog.SelectionStart = $tbLog.Text.Length; $tbLog.ScrollToCaret() }
}

$timer = New-Object System.Windows.Forms.Timer
$timer.Interval = 1000
$timer.Add_Tick({ Poll })
$timer.Start()
$form.Add_Shown({ Poll })

$form.Add_FormClosing({
    if (Test-Port 8080) {
        $r = [System.Windows.Forms.MessageBox]::Show("Stop the sim and the robot's software?", "omni-robot sim", "YesNoCancel", "Question")
        if ($r -eq "Cancel") { $_.Cancel = $true; return }
        if ($r -eq "Yes") {
            [void](Invoke-Http "POST" "/api/stop" @{})
            & $Wsl -d $Distro -- bash $OmniSh stop-console | Out-Null
        }
    }
})

[void]$form.ShowDialog()
