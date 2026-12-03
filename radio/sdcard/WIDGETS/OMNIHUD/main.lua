-- OMNIHUD -- single-window HUD for the omni robot (the SO-101 arm robot) on
-- the RadioMaster TX15.
--
-- Same grey/blue LVGL look as the Air75's WHOOPHUD (the drone package this is
-- adapted from). Read-only: it never writes to the robot. Two sources, on
-- purpose:
--
--   * this radio's own output channels -- the drive switch (ch 5), the guard
--     bypass (ch 6), the sticks. Always live: exactly what you are commanding,
--     link or no link.
--   * CRSF telemetry -- the ELRS receiver's link stats, and what the robot's
--     Teensy sends back on the receiver's TX line: the battery frame (pack
--     volts / amps / mAh / %), the flight-mode text (the MCU's state and its
--     faults) and attitude (heading). See radio/README.md "Telemetry
--     contract" -- until the firmware's CRSF is written (a stub today) only
--     the link stats arrive, and the robot panels say so.
--
-- The robot's RC mapping (firmware.cpp, mode_manager_node.cpp):
--   ch 1 strafe right, ch 2 forward, ch 4 turn right, ch 3 unused;
--   ch 5 > 0.5 = drive (SD fully down: always through the robot computer, the
--   lidar guard on); ch 6 high = hold the lidar guard off (SF, momentary);
--   ch 7 = the speed mode (SC, Dec 1): up slow, middle medium, down fast
--   (mode_manager rc_speed_channel; it rules while the radio is linked);
--   ch 8 = SA, 3-position (Dec 2): up off, middle DIRECT (the firmware's MANUAL:
--   the sticks to the base at SC's top speed, through its ramp, no guard), down RAW
--   (the same with no ramp: the sticks' speeds straight to the wheels) -- the
--   only way into MANUAL, on a flip.
--
-- Requires EdgeTX 2.11+ for the LVGL Lua API.

local C = {
  bg      = lcd.RGB(0x14171C),
  panel   = lcd.RGB(0x1E232B),
  track   = lcd.RGB(0x0B0D10),
  border  = lcd.RGB(0x3A4250),
  text    = lcd.RGB(0xECEFF4),
  dim     = lcd.RGB(0x93A0B2),
  accent  = lcd.RGB(0x4FA8FF),
  cyan    = lcd.RGB(0x6FD3FF),
  ok      = lcd.RGB(0x3ECF8E),
  amber   = lcd.RGB(0xFFB020),
  orange  = lcd.RGB(0xFF7A1A),   -- the robot's own bumper orange, for its identity bits
  warn    = lcd.RGB(0xFF4D4D),
  off     = lcd.RGB(0x556070),
}

-- Display ranges, not limits.
local FS = {
  curr = 30.0,     -- A: ~20 A in a 420 W burst at the 21 V stop (design.md 4.7, est)
}

-- The pack: HRB 6S 3300 mAh LiPo (design.md 2). The robot ramps to a stop at
-- 21.0 V (3.50 V a cell) and re-arms from a fault at 22.2 V, so the HUD's
-- critical line is the robot's own stop.
local CELLS = 6
local CELL = {
  crit = 3.50,     -- the robot's ramped stop (21.0 V)
  low  = 3.65,     -- amber
  full = 4.20,
}

-- Resting LiPo curve, (volts a cell, fraction). Only used when the robot does
-- not send Bat% itself.
local LIPO_CURVE = {
  { 4.20, 1.00 }, { 4.11, 0.90 }, { 4.02, 0.80 }, { 3.95, 0.70 },
  { 3.87, 0.60 }, { 3.84, 0.50 }, { 3.80, 0.40 }, { 3.77, 0.30 },
  { 3.73, 0.20 }, { 3.69, 0.10 }, { 3.61, 0.05 }, { 3.50, 0.00 },
}

-- Widget Settings (long-press the HUD -> Settings): the path that always works.
local options = {
  { "Sounds", BOOL, 1 },
  { "BattAlarm", BOOL, 1 },
  { "TimerSw", SOURCE, 0 },
}

local function opt(o, key, dflt)
  if o == nil then return dflt end
  local v = o[key]
  if v == nil then return dflt end
  return v
end

-- ---------------------------------------------------------------------------
-- sensors + channels
-- ---------------------------------------------------------------------------

-- Receiver link stats arrive as soon as the receiver is bound; the rest are
-- the robot's (radio/README.md "Telemetry contract").
local SENSOR = {
  pack_v   = "RxBt",
  pack_pct = "Bat%",
  curr     = "Curr",
  capa     = "Capa",
  rssi     = "1RSS",
  lq       = "RQly",
  snr      = "RSNR",
  tpwr     = "TPWR",
  rfmd     = "RFMD",
  fm       = "FM",
  yaw      = "Yaw",
}

local ids = {}

local function probe()
  for key, name in pairs(SENSOR) do
    if not ids[key] then
      local info = getFieldInfo(name)
      ids[key] = info and info.id or false
    end
  end
end

-- RQly is the link: rssiSource is none in this model, so getRSSI() is no use.
local function linkUp()
  local lqId = ids.lq
  if not lqId then probe(); lqId = ids.lq end
  if lqId then
    local lq = getValue(lqId)
    if lq ~= nil and type(lq) == "number" and lq > 0 then return true end
  end
  if getRSSI == nil then return false end
  local r = getRSSI()
  return r ~= nil and r > 0
end

-- nil when the sensor does not exist or the link is down: a stale number that
-- looks current is worse than a dash.
local function sensor(key)
  local id = ids[key]
  if not id then probe(); id = ids[key] end
  if not id then return nil end
  if not linkUp() then return nil end
  local v = getValue(id)
  if key ~= "fm" and type(v) ~= "number" then return nil end
  return v
end

-- the robot itself is talking (not just the receiver): its battery or state
local function robotTelemetry()
  return sensor("pack_v") ~= nil or sensor("fm") ~= nil
end

-- Teensy alive on USB / a bench supply with no pack: the robot answers but
-- reads under 5 V. Not a low battery; never speak a battery warning for it.
local function packMissing()
  local v = sensor("pack_v")
  return v ~= nil and v < 5.0
end

local CH = { strafe = 1, fwd = 2, turn = 4, drive = 5, guard = 6, speed = 7, direct = 8 }

local function chFrac(n)
  local v = getValue("ch" .. n)
  if v == nil or type(v) ~= "number" then return 0 end
  return v / 1024.0
end

-- the firmware's own test: ch 5 > 0.5 (SD is 3-position on this radio: only
-- fully down drives)
local function driveOn() return chFrac(CH.drive) > 0.5 end
local function guardBypass() return chFrac(CH.guard) > 0.5 end
-- SA on ch 8 (Dec 1; 3-position Dec 2): the firmware's MANUAL, the sticks to the
-- base with no lidar guard; middle through its ramp, down RAW (no ramp); the only
-- way into it (a flip, firmware.h). No channel is no switch (not "middle")
local function saValue()
  local v = getValue("ch" .. CH.direct)
  if v == nil or type(v) ~= "number" then return -1 end
  return v / 1024.0
end
local function directOn() return saValue() > -0.5 end
local function rawOn() return saValue() > 0.5 end

-- the header chip: RAW / DIRECT beat DRIVE beats SAFE
local function driveWord()
  if rawOn() then return "RAW" end
  if directOn() then return "DIRECT" end
  return driveOn() and "DRIVE" or "SAFE"
end
local function driveColour()
  if directOn() then return C.warn end
  return driveOn() and C.amber or C.ok
end

-- the speed mode switch (SC on ch 7), as mode_manager reads it: below -1/3
-- slow (SC up, the power-on position), above +1/3 fast, else medium
local function speedKey()
  local v = chFrac(CH.speed)
  if v < -0.33 then return "slow" end
  if v > 0.33 then return "fast" end
  return "medium"
end
local SPEED_TEXT = { slow = "SLOW", medium = "MED", fast = "FAST" }
local function speedText() return SPEED_TEXT[speedKey()] end

-- how hard the sticks ask to translate, 0..100 (the robot's speed cap scales it)
local function stickPct()
  local x, y = chFrac(CH.strafe), chFrac(CH.fwd)
  local m = math.sqrt(x * x + y * y)
  if m > 1 then m = 1 end
  return m * 100
end

local function turnPct()
  return math.abs(chFrac(CH.turn)) * 100
end

-- ---------------------------------------------------------------------------
-- the robot's state, from the flight-mode text: "<STATE>[ <FLAG> ...]"
-- ---------------------------------------------------------------------------

local STATES = {
  BOOT     = { text = "BOOT",   colour = "dim",   snd = nil },
  SAFE     = { text = "SAFE",   colour = "ok",    snd = "stsafe" },
  DISARMED = { text = "SAFE",   colour = "ok",    snd = "stsafe" },
  AUTO     = { text = "ACTIVE", colour = "accent", snd = "stauto" },
  MANUAL   = { text = "DIRECT", colour = "amber", snd = "stman" },
  ESTOP    = { text = "E-STOP", colour = "warn",  snd = "stestop" },
  FAULT    = { text = "FAULT",  colour = "warn",  snd = "stfault" },
}

local function fmWords()
  local fm = sensor("fm")
  if fm == nil then return nil, nil end
  fm = tostring(fm)
  if fm == "" or fm == "0" then return nil, nil end
  local u = string.upper(fm)
  local first, rest = string.match(u, "^%s*(%S+)%s*(.*)$")
  if first == nil then return nil, nil end
  if rest == "" then rest = nil end
  return first, rest
end

-- the state's key in STATES, or the raw word, or nil without telemetry
local function stateKey()
  local first = fmWords()
  return first
end

local function stateText()
  local k = stateKey()
  if k == nil then return "--" end
  local s = STATES[k]
  if s then return s.text end
  return string.sub(k, 1, 8)
end

local function stateColour()
  local k = stateKey()
  if k == nil then return C.off end
  local s = STATES[k]
  if s then return C[s.colour] end
  return C.text
end

-- the first fault flag (and "+" when there are more), "NONE", or "--"
local function faultText()
  local first, rest = fmWords()
  if first == nil then return "--" end
  if rest == nil then return "NONE" end
  local f1, more = string.match(rest, "^(%S+)%s*(.*)$")
  f1 = string.sub(f1 or rest, 1, 7)
  if more ~= nil and more ~= "" then return f1 .. "+" end
  return f1
end

local function faultColour()
  local first, rest = fmWords()
  if first == nil then return C.off end
  if rest == nil then return C.ok end
  if first == "FAULT" or first == "ESTOP" then return C.warn end
  return C.amber
end

-- the lidar guard as the radio can know it: bypassed by SF, absent in the
-- firmware's direct MANUAL drive, otherwise on (the console can still switch
-- it off: the radio does not see that)
local function guardText()
  if directOn() then return "NONE" end
  if guardBypass() then return "BYPASS" end
  local k = stateKey()
  if k == nil then return "--" end
  if k == "MANUAL" then return "NONE" end
  return "ON"
end

local function guardColour()
  if directOn() or guardBypass() or stateKey() == "MANUAL" then return C.warn end
  if stateKey() == nil then return C.off end
  return C.ok
end

local function speedColour()
  local k = speedKey()
  if k == "fast" then return C.amber end
  if k == "medium" then return C.accent end
  return C.ok
end

local function headingText()
  local y = sensor("yaw")
  if y == nil then return "--" end
  local d = math.floor(y + 0.5) % 360
  return string.format("%03d DEG", d)
end

-- ---------------------------------------------------------------------------
-- transmitter battery (radio.yml: vBatMin 64 / vBatMax 84 -> 6.4-8.4 V)
-- ---------------------------------------------------------------------------

local TX_FALLBACK_LO, TX_FALLBACK_HI = 6.4, 8.4

local function normVolts(v)
  if type(v) ~= "number" then return nil end
  if v > 30 then return v / 10.0 end
  return v
end

local txRange
local function txBattRange()
  if txRange then return txRange[1], txRange[2] end
  local lo, hi = TX_FALLBACK_LO, TX_FALLBACK_HI
  if getGeneralSettings ~= nil then
    local ok, gs = pcall(getGeneralSettings)
    if ok and type(gs) == "table" then
      local a, b = normVolts(gs.battMin), normVolts(gs.battMax)
      if a and b and b > a and a >= 3 and b <= 30 then lo, hi = a, b end
    end
  end
  txRange = { lo, hi }
  return lo, hi
end

local function txBatt()
  local ok, v = pcall(getValue, "tx-voltage")
  if not ok then return nil, nil end
  v = normVolts(v)
  if v == nil or v <= 0 then return nil, nil end
  local lo, hi = txBattRange()
  local f = (v - lo) / (hi - lo)
  if f < 0 then f = 0 end
  if f > 1 then f = 1 end
  return f, v
end

local function txBattColour()
  local f = txBatt()
  if f == nil then return C.off end
  if f <= 0.20 then return C.warn end
  if f <= 0.45 then return C.amber end
  return C.ok
end

-- ---------------------------------------------------------------------------
-- callouts -- on CHANGES only: every position is adopted silently first, so a
-- power-up announces nothing (the Air75 / WLR annunciator pattern)
-- ---------------------------------------------------------------------------

local SND = "/SOUNDS/en/OMNI/"

local function play(name)
  if playFile then playFile(SND .. name .. ".wav") end
end

local ann = { drive = nil, guard = nil, direct = nil, speed = nil, state = nil, enabled = true }
local SPEED_SND = { slow = "spslow", medium = "spmed", fast = "spfast" }

local function announce()
  if not ann.enabled then return end
  local d, g = driveOn(), guardBypass()

  if ann.drive == nil then ann.drive = d
  elseif d ~= ann.drive then ann.drive = d; play(d and "driveon" or "driveoff") end

  if ann.guard == nil then ann.guard = g
  elseif g ~= ann.guard then ann.guard = g; play(g and "guardoff" or "guardon") end

  -- SA (Dec 2, 3-position): "direct drive, no guard" (middle), "raw drive, no
  -- limits" (down), "direct drive off" (up)
  local dr = rawOn() and "raw" or (directOn() and "direct" or "off")
  if ann.direct == nil then ann.direct = dr
  elseif dr ~= ann.direct then
    ann.direct = dr
    play(dr == "raw" and "straw" or (dr == "direct" and "stman" or "diroff"))
  end

  local sp = speedKey()
  if ann.speed == nil then ann.speed = sp
  elseif sp ~= ann.speed then ann.speed = sp; play(SPEED_SND[sp]) end

  -- the robot's state: only known words, and never off a missing reading (a
  -- dropped link must not sound like a state change)
  local k = stateKey()
  if k ~= nil and STATES[k] ~= nil then
    local norm = STATES[k].text
    if ann.state == nil then ann.state = norm
    elseif norm ~= ann.state then
      ann.state = norm
      if STATES[k].snd then play(STATES[k].snd) end
    end
  end
end

-- ---------------------------------------------------------------------------
-- robot battery warnings: 25 % once, critical (10 %, or the cells at 3.55 V)
-- once then every 10 s. EMA + 800 ms confirm so an acceleration's sag (the
-- AK40-10s pull ~20 A in a burst) does not call it.
-- ---------------------------------------------------------------------------

local BAT = {
  lowPct = 25, critPct = 10, resetPct = 40, repeatMs = 10000,
  emaAlpha = 0.05, confirmMs = 800,
}

local batWarn = { lowDone = false, critLast = 0, ema = nil, lowSince = 0, critSince = 0 }

local optBattAlarm = true
local battAlarmOverride = nil

local function battAlarmsEnabled()
  if battAlarmOverride ~= nil then return battAlarmOverride end
  return optBattAlarm
end

local function lipoFrac(cell)
  if cell == nil then return 0 end
  if cell >= LIPO_CURVE[1][1] then return 1 end
  local last = LIPO_CURVE[#LIPO_CURVE]
  if cell <= last[1] then return 0 end
  for i = 1, #LIPO_CURVE - 1 do
    local hiV, hiF = LIPO_CURVE[i][1], LIPO_CURVE[i][2]
    local loV, loF = LIPO_CURVE[i + 1][1], LIPO_CURVE[i + 1][2]
    if cell <= hiV and cell > loV then
      return loF + (hiF - loF) * (cell - loV) / (hiV - loV)
    end
  end
  return 0
end

local function cellV()
  local v = sensor("pack_v")
  if v == nil then return nil end
  return v / CELLS
end

-- percent 0..100: the robot's own Bat% when it sends one, else the LiPo curve
local function packPct()
  if packMissing() then return nil end
  local pct = sensor("pack_pct")
  if pct ~= nil then
    if pct < 0 then pct = 0 end
    if pct > 100 then pct = 100 end
    return pct
  end
  local c = cellV()
  if c == nil then return nil end
  return lipoFrac(c) * 100
end

local function battFrac()
  local p = packPct()
  if p == nil then return 0 end
  return p / 100.0
end

local function cellColour(c)
  if c == nil then return C.off end
  if c <= CELL.crit then return C.warn end
  if c <= CELL.low then return C.amber end
  return C.ok
end

local function batteryTick(now)
  local raw = packPct()
  if raw == nil then
    batWarn.ema, batWarn.lowDone, batWarn.critLast = nil, false, 0
    batWarn.lowSince, batWarn.critSince = 0, 0
    return
  end
  if batWarn.ema == nil then batWarn.ema = raw
  else batWarn.ema = batWarn.ema + BAT.emaAlpha * (raw - batWarn.ema) end
  local pct = batWarn.ema

  if pct > BAT.resetPct then
    batWarn.lowDone, batWarn.critLast, batWarn.lowSince, batWarn.critSince = false, 0, 0, 0
    return
  end
  if pct <= BAT.critPct then
    batWarn.lowSince = 0
    if batWarn.critSince == 0 then batWarn.critSince = now end
    if now - batWarn.critSince >= BAT.confirmMs
       and (batWarn.critLast == 0 or now - batWarn.critLast >= BAT.repeatMs) then
      batWarn.critLast = now
      if battAlarmsEnabled() then play("batcrit") end
    end
    batWarn.lowDone = true
  elseif pct <= BAT.lowPct then
    batWarn.critSince = 0
    if batWarn.lowSince == 0 then batWarn.lowSince = now end
    if not batWarn.lowDone and now - batWarn.lowSince >= BAT.confirmMs then
      batWarn.lowDone = true
      if battAlarmsEnabled() then play("batlow") end
    end
  else
    batWarn.lowSince, batWarn.critSince = 0, 0
  end
end

-- ---------------------------------------------------------------------------
-- timers: DRIVE TIME (automatic, while the drive switch is on) and TIMER
-- (manual stopwatch: S1, the header button, or the TimerSw option)
-- ---------------------------------------------------------------------------

local function nowMs() return getTime() * 10 end

local driveT = { running = false, startedAt = 0, elapsed = 0 }
local manT = { running = false, startedAt = 0, elapsed = 0 }

local function driveTimerTick()
  local d = driveOn()
  if d and not driveT.running then
    driveT.running, driveT.startedAt, driveT.elapsed = true, nowMs(), 0
  elseif not d and driveT.running then
    driveT.running = false
    driveT.elapsed = nowMs() - driveT.startedAt
  end
end

local function driveElapsedMs()
  if driveT.running then return nowMs() - driveT.startedAt end
  return driveT.elapsed
end

local function toggleManualTimer()
  if manT.running then
    manT.running = false
    manT.elapsed = nowMs() - manT.startedAt
  else
    manT.running, manT.startedAt, manT.elapsed = true, nowMs(), 0
  end
end

local function manElapsedMs()
  if manT.running then return nowMs() - manT.startedAt end
  return manT.elapsed
end

local function fmtClock(ms)
  local s = math.floor(math.max(0, ms) / 1000)
  return string.format("%02d:%02d", math.floor(s / 60), s % 60)
end

-- LED buttons: getValue("SW1") / ("SW6"), UPPERCASE (confirmed on this radio
-- with the Air75 package's BTNDBG prober). Any edge toggles; adopted silently.
local BTN_TIMER, BTN_ALARM = "SW1", "SW6"
local ledState = {}

local function ledPressed(name)
  local ok, v = pcall(getValue, name)
  if not ok or v == nil or type(v) ~= "number" then return false end
  local on = v > 0
  local prev = ledState[name]
  ledState[name] = on
  if prev == nil then return false end
  return on ~= prev
end

local function ledTick(useBuiltinTimer)
  if useBuiltinTimer and ledPressed(BTN_TIMER) then toggleManualTimer() end
  if ledPressed(BTN_ALARM) then battAlarmOverride = not battAlarmsEnabled() end
end

local timerSw = { last = nil, src = nil }

local function timerSwTick(src)
  if src == nil or src == 0 then
    timerSw.last, timerSw.src = nil, nil
    return
  end
  if src ~= timerSw.src then timerSw.src, timerSw.last = src, nil end
  local ok, v = pcall(getValue, src)
  if not ok or v == nil or type(v) ~= "number" then return end
  local on = v > 0
  if timerSw.last == nil then timerSw.last = on
  elseif on ~= timerSw.last then
    timerSw.last = on
    toggleManualTimer()
  end
end

-- ---------------------------------------------------------------------------
-- drawing helpers + layout
-- ---------------------------------------------------------------------------

local DASH = "--"

local function chip(p, x, y, w, h, text, colour)
  p:rectangle({ x = x, y = y, w = w, h = h, rounded = math.floor(h / 2),
                thickness = 2, filled = false, color = colour })
  p:label({ x = x, y = y + math.floor((h - 16) / 2), w = w, align = CENTER,
            font = BOLD, text = text, color = colour })
end

local PAD = 6
local HDR = 46

local function layout(w, h)
  local L = { w = w, h = h }
  L.full = (w >= 400 and h >= 240)
  L.mid = (not L.full) and (w >= 220 and h >= 120)
  if L.full then
    L.hdr = HDR
    local rowCH = 40
    L.rowC = { x = PAD, y = h - PAD - rowCH, w = w - PAD * 2, h = rowCH }
    local bodyY = HDR + PAD
    local bodyH = L.rowC.y - PAD - bodyY
    L.battCol = { x = PAD, y = bodyY, w = math.floor(w * 0.31), h = bodyH }
    local rx = L.battCol.x + L.battCol.w + PAD
    L.rightCol = { x = rx, w = w - rx - PAD }
    local statH = math.floor(bodyH * 0.34)
    local stripH = 40
    L.stats = { y = bodyY, h = statH }
    L.strip = { y = bodyY + statH + PAD, h = stripH }
    L.chips = { y = L.strip.y + stripH + PAD,
                h = bodyY + bodyH - (L.strip.y + stripH + PAD) }
  elseif L.mid then
    L.hdr = 26
  end
  return L
end

local CAP_H, VAL_H = 13, 32

local function statTile(root, x, y, w, h, caption, unit, valueText, valueColour)
  local p = root:box({ x = x, y = y, w = w, h = h, scrollBar = false })
  p:rectangle({ x = 0, y = 0, w = w, h = h, rounded = 6, filled = true, color = C.panel })
  local capY = 6
  local unitY = h - CAP_H - 2
  local bandTop = capY + CAP_H + 1
  local valY = bandTop + math.max(0, math.floor((unitY - bandTop - VAL_H) / 2))
  p:label({ x = 0, y = capY, w = w, align = CENTER, font = SMLSIZE, text = caption, color = C.dim })
  p:label({ x = 0, y = valY, w = w, align = CENTER, font = DBLSIZE, text = valueText, color = valueColour })
  p:label({ x = 0, y = unitY, w = w, align = CENTER, font = SMLSIZE, text = unit, color = C.dim })
  return p
end

-- ---------------------------------------------------------------------------
-- pieces
-- ---------------------------------------------------------------------------

local function buildHeader(root, L)
  local w = L.w
  root:rectangle({ x = 0, y = 0, w = w, h = L.hdr, filled = true, color = C.panel })
  root:line({ thickness = 2, color = C.accent, pts = { { 0, L.hdr }, { w, L.hdr } } })

  local capY, rowY, rowH, gap = 2, 16, 26, 6
  local chipW = math.min(92, math.floor(w * 0.20))
  root:label({ x = PAD, y = capY, w = chipW, align = CENTER, font = SMLSIZE,
               text = "DRIVE  SD", color = C.dim })
  root:build({
    { type = "rectangle", x = PAD, y = rowY, w = chipW, h = rowH,
      rounded = 13, thickness = 2, filled = false,
      color = driveColour },
    { type = "label", x = PAD, y = rowY + 5, w = chipW, align = CENTER, font = BOLD,
      text = driveWord,
      color = driveColour },
  })

  if L.full then
    local timerX = PAD + chipW + gap
    local timerW = 84
    root:label({ x = timerX, y = capY, w = timerW, align = CENTER, font = SMLSIZE,
                 text = "TIMER  S1", color = C.dim })
    root:button({ x = timerX, y = rowY, w = timerW, h = rowH, cornerRadius = 6, font = BOLD,
                  text = function() return fmtClock(manElapsedMs()) end,
                  color = function() return manT.running and C.accent or C.panel end,
                  textColor = function() return manT.running and C.bg or C.text end,
                  press = function()
                    toggleManualTimer()
                    return manT.running and 1 or 0
                  end })

    local almX = timerX + timerW + gap
    local almW = 84
    root:label({ x = almX, y = capY, w = almW, align = CENTER, font = SMLSIZE,
                 text = "BATT ALM  S6", color = C.dim })
    root:button({ x = almX, y = rowY, w = almW, h = rowH, cornerRadius = 6, font = BOLD,
                  text = function() return battAlarmsEnabled() and "ON" or "MUTE" end,
                  color = function() return battAlarmsEnabled() and C.ok or C.panel end,
                  textColor = function() return battAlarmsEnabled() and C.bg or C.text end,
                  press = function()
                    battAlarmOverride = not battAlarmsEnabled()
                    return battAlarmOverride and 0 or 1
                  end })

    local txX = almX + almW + gap
    local txW = 86
    local icoW, icoH = 26, 13
    local icoY = rowY + math.floor((rowH - icoH) / 2)
    root:label({ x = txX, y = capY, w = txW, align = CENTER, font = SMLSIZE,
                 text = "TX BATT", color = C.dim })
    root:rectangle({ x = txX, y = icoY, w = icoW, h = icoH, rounded = 2,
                     thickness = 2, filled = false, color = txBattColour })
    root:rectangle({ x = txX + 3, y = icoY + 3, h = icoH - 6, w = 2,
                     filled = true, color = txBattColour,
                     size = function()
                       local f = txBatt() or 0
                       return math.max(1, math.floor((icoW - 6) * f)), icoH - 6
                     end })
    root:rectangle({ x = txX + icoW, y = icoY + 4, w = 3, h = icoH - 8,
                     filled = true, color = txBattColour })
    root:label({ x = txX + icoW + 8, y = rowY + 4, w = txW - icoW - 8, align = RIGHT, font = BOLD,
                 text = function()
                   local f = txBatt()
                   if f == nil then return DASH end
                   return string.format("%.0f%%", f * 100)
                 end,
                 color = txBattColour })

    local linkX = txX + txW + gap
    local linkW = w - PAD - linkX
    root:label({ x = linkX, y = capY, w = linkW, align = RIGHT, font = SMLSIZE,
                 text = "LINK", color = C.dim })
    root:label({ x = linkX, y = rowY + 4, w = linkW, align = RIGHT, font = BOLD,
                 text = function()
                   local lq = sensor("lq")
                   if lq == nil then return "LQ --" end
                   return string.format("LQ %d", math.floor(lq + 0.5))
                 end,
                 color = function()
                   local lq = sensor("lq")
                   if lq == nil then return C.off end
                   if lq < 50 then return C.warn end
                   if lq < 80 then return C.amber end
                   return C.ok
                 end })
  end
end

-- The robot's pack, full body height: arc by percent with a needle, the big
-- percentage, the pack voltage, then the cell voltage and mAh drawn.
local function buildBattery(root, L)
  local Bc = L.battCol
  local p1 = root:box({ x = Bc.x, y = Bc.y, w = Bc.w, h = Bc.h, scrollBar = false })
  p1:rectangle({ x = 0, y = 0, w = Bc.w, h = Bc.h, rounded = 8, filled = true, color = C.panel })
  p1:label({ x = 0, y = 4, w = Bc.w, align = CENTER, font = SMLSIZE,
             text = "ROBOT 6S", color = C.dim })

  local thick = 16
  local TEXT_BLOCK = 62
  local r = math.floor(math.min(Bc.w - 28, Bc.h - TEXT_BLOCK - 44) / 2)
  local cx = math.floor(Bc.w / 2)
  local cy = r + math.floor(thick / 2) + 20

  p1:arc({ x = cx, y = cy, radius = r, thickness = thick, rounded = true,
           startAngle = 135, endAngle = 405, color = C.track, bgColor = C.track, bgOpacity = 0 })
  p1:arc({ x = cx, y = cy, radius = r, thickness = thick, rounded = true,
           startAngle = 135,
           endAngle = function() return 135 + math.floor(270 * battFrac()) end,
           color = function()
             if packPct() == nil then return C.off end
             local f = battFrac()
             if f <= 0.10 then return C.warn end
             if f <= 0.25 then return C.amber end
             return C.ok
           end,
           bgColor = C.track, bgOpacity = 0 })
  p1:line({ thickness = 4, rounded = true, color = C.text,
            pts = function()
              local a = math.rad(135 + 270 * battFrac())
              local inner = r - thick - 6
              return {
                { math.floor(cx + inner * math.cos(a)), math.floor(cy + inner * math.sin(a)) },
                { math.floor(cx + r * math.cos(a)), math.floor(cy + r * math.sin(a)) },
              }
            end })
  p1:label({ x = 0, y = cy - 24, w = Bc.w, align = CENTER, font = XXLSIZE,
             text = function()
               local p = packPct()
               if p == nil then return DASH end
               return string.format("%.0f%%", p)
             end,
             color = function() return packPct() == nil and C.off or C.text end })

  local voltY = Bc.h - TEXT_BLOCK + 4
  p1:label({ x = 0, y = voltY, w = Bc.w, align = CENTER, font = DBLSIZE,
             text = function()
               if packMissing() then return DASH end
               local v = sensor("pack_v")
               if v == nil then return DASH end
               return string.format("%.1fV", v)
             end,
             color = function()
               if packMissing() then return C.off end
               return cellColour(cellV())
             end })
  p1:label({ x = 0, y = voltY + 38, w = Bc.w, align = CENTER, font = BOLD,
             text = function()
               if packMissing() then return "NO PACK" end
               local c = cellV()
               if c == nil then return robotTelemetry() and DASH or "NO ROBOT" end
               local m = sensor("capa")
               if m == nil then return string.format("%.2f V/cell", c) end
               return string.format("%.2fV %.0fmAh", c, m)
             end,
             color = function()
               if packMissing() then return C.warn end
               return C.dim
             end })
end

-- current, power, sticks
local function buildStats(root, L)
  local A = L.stats
  local Rc = L.rightCol
  local colW = math.floor((Rc.w - PAD * 2) / 3)

  statTile(root, Rc.x, A.y, colW, A.h, "CURRENT", "AMPS",
           function()
             local v = sensor("curr")
             if v == nil then return DASH end
             return string.format("%.1f", v)
           end,
           function()
             local v = sensor("curr")
             if v == nil then return C.off end
             if v > FS.curr * 0.85 then return C.warn end
             return C.cyan
           end)

  statTile(root, Rc.x + colW + PAD, A.y, colW, A.h, "POWER", "WATTS",
           function()
             local v, i = sensor("pack_v"), sensor("curr")
             if v == nil or i == nil then return DASH end
             return string.format("%.0f", v * i)
           end,
           function()
             local v, i = sensor("pack_v"), sensor("curr")
             if v == nil or i == nil then return C.off end
             if v * i > 400 then return C.amber end
             return C.accent
           end)

  local p = statTile(root, Rc.x + (colW + PAD) * 2, A.y, colW, A.h, "STICKS", "",
                     function() return string.format("%.0f%%", stickPct()) end,
                     function() return driveOn() and C.amber or C.off end)
  -- translation demand bar, and a thin turn bar under it
  p:rectangle({ x = 10, y = A.h - 15, w = colW - 20, h = 7, rounded = 3, filled = true, color = C.track })
  p:rectangle({ x = 10, y = A.h - 15, h = 7, rounded = 3, filled = true, w = 4,
                color = function() return driveOn() and C.amber or C.off end,
                size = function() return math.max(4, math.floor((colW - 20) * stickPct() / 100.0)), 7 end })
  p:rectangle({ x = 10, y = A.h - 6, w = colW - 20, h = 3, rounded = 1, filled = true, color = C.track })
  p:rectangle({ x = 10, y = A.h - 6, h = 3, rounded = 1, filled = true, w = 2, color = C.cyan,
                size = function() return math.max(2, math.floor((colW - 20) * turnPct() / 100.0)), 3 end })
end

-- the receiver's link stats
local function buildStrip(root, L)
  local St = L.strip
  local Rc = L.rightCol
  local p = root:box({ x = Rc.x, y = St.y, w = Rc.w, h = St.h, scrollBar = false })
  p:rectangle({ x = 0, y = 0, w = Rc.w, h = St.h, rounded = 6, filled = true, color = C.panel })

  local function num(key, fmt)
    return function()
      local v = sensor(key)
      if v == nil then return DASH end
      return string.format(fmt, v)
    end
  end
  local items = {
    { cap = "RSSI dBm", text = num("rssi", "%.0f"),
      colour = function()
        local v = sensor("rssi")
        if v == nil then return C.off end
        if v < -95 then return C.warn end
        if v < -80 then return C.amber end
        return C.accent
      end },
    { cap = "SNR dB", text = num("snr", "%.0f"),
      colour = function()
        local v = sensor("snr")
        if v == nil then return C.off end
        if v < 4 then return C.warn end
        if v < 10 then return C.amber end
        return C.ok
      end },
    { cap = "TX mW", text = num("tpwr", "%.0f"),
      colour = function() return sensor("tpwr") == nil and C.off or C.cyan end },
    { cap = "RF MODE", text = num("rfmd", "%.0f"),
      colour = function() return sensor("rfmd") == nil and C.off or C.cyan end },
  }
  local n = #items
  local cw = math.floor(Rc.w / n)
  for i, item in ipairs(items) do
    local x = (i - 1) * cw
    p:label({ x = x, y = 4, w = cw, align = CENTER, font = SMLSIZE, text = item.cap, color = C.dim })
    p:label({ x = x, y = 20, w = cw, align = CENTER, font = BOLD, text = item.text, color = item.colour })
  end
end

-- the robot's picture beside four state chips: ROBOT, GUARD, SPEED (SC), FAULT
local function buildChips(root, L)
  local Ch = L.chips
  local Rc = L.rightCol
  local p = root:box({ x = Rc.x, y = Ch.y, w = Rc.w, h = Ch.h, scrollBar = false })
  p:rectangle({ x = 0, y = 0, w = Rc.w, h = Ch.h, rounded = 6, filled = true, color = C.panel })

  local photoW = 0
  local side = math.min(Ch.h - 10, 82)
  if Rc.w - side - 12 >= 210 and side >= 56 then
    photoW = side + 10
    p:image({ x = 5, y = math.floor((Ch.h - side) / 2), w = side, h = side,
              file = "/IMAGES/omnibot.png" })
  end

  local gridX = photoW + 6
  local gridW = Rc.w - gridX - 6
  local colW = math.floor((gridW - 6) / 2)
  local items = {
    { label = "ROBOT",   text = stateText,   colour = stateColour },
    { label = "GUARD",   text = guardText,   colour = guardColour },
    { label = "SPEED SC", text = speedText,  colour = speedColour },
    { label = "FAULT",   text = faultText,   colour = faultColour },
    -- (HEADING gave its place to SPEED on Dec 1: the firmware sends no heading
    -- telemetry yet; headingText stays for when it does)
  }
  local nCol = 2
  local rowGap = math.floor((Ch.h - 2 * 40) / 3)
  if rowGap < 2 then rowGap = 2 end
  for i, item in ipairs(items) do
    local col = (i - 1) % nCol
    local row = math.floor((i - 1) / nCol)
    local x = gridX + col * (colW + 6)
    local y = rowGap + row * (40 + rowGap)
    p:label({ x = x, y = y, w = colW, align = CENTER, font = SMLSIZE, text = item.label, color = C.dim })
    chip(p, x, y + 14, colW, 26, item.text, item.colour)
  end
end

local function buildRowC(root, L)
  local Cc = L.rowC
  local p1 = root:box({ x = Cc.x, y = Cc.y, w = Cc.w, h = Cc.h, scrollBar = false })
  p1:rectangle({ x = 0, y = 0, w = Cc.w, h = Cc.h, rounded = 6, filled = true, color = C.panel })
  p1:label({ x = 8, y = 3, font = SMLSIZE, text = "DRIVE TIME", color = C.dim })
  p1:label({ x = 8, y = 18, font = SMLSIZE, color = C.amber,
             visible = function() return not L.appMode end,
             text = "buttons need app mode - or use widget settings" })
  p1:label({ x = 8, y = 18, font = SMLSIZE, color = C.warn,
             visible = function() return L.appMode and guardBypass() end,
             text = "LIDAR GUARD HELD OFF" })
  p1:label({ x = 0, y = 4, w = Cc.w - 10, align = RIGHT, font = DBLSIZE,
             text = function() return fmtClock(driveElapsedMs()) end,
             color = function() return driveT.running and C.amber or C.text end })
end

-- over the right column only: the battery panel stays visible underneath
local function buildWaiting(root, L)
  local Rc = L.rightCol
  local y = L.stats.y
  local h = L.chips.y + L.chips.h - y
  local p = root:box({ x = Rc.x, y = y, w = Rc.w, h = h, scrollBar = false,
                       visible = function() return not linkUp() end })
  p:rectangle({ x = 0, y = 0, w = Rc.w, h = h, rounded = 6, filled = true, color = C.panel })
  p:image({ x = math.floor((Rc.w - 82) / 2), y = math.floor(h / 2) - 98, w = 82, h = 82,
            file = "/IMAGES/omnibot.png" })
  p:label({ x = 0, y = math.floor(h / 2) - 6, w = Rc.w, align = CENTER, font = DBLSIZE,
            text = "NO TELEMETRY", color = C.amber })
  p:label({ x = 0, y = math.floor(h / 2) + 32, w = Rc.w, align = CENTER, font = SMLSIZE,
            text = "switches and sticks are still live", color = C.dim })
end

local function buildTiny(root, L)
  root:build({
    { type = "rectangle", x = 2, y = math.floor(L.h / 2) - 12, w = L.w - 4, h = 24,
      rounded = 12, thickness = 2, filled = false,
      color = driveColour },
    { type = "label", x = 2, y = math.floor(L.h / 2) - 9, w = L.w - 4, align = CENTER,
      font = BOLD, text = driveWord,
      color = driveColour },
  })
end

local function buildCompact(root, L)
  root:rectangle({ x = 0, y = 0, w = L.w, h = L.hdr, filled = true, color = C.panel })
  root:line({ thickness = 1, color = C.accent, pts = { { 0, L.hdr }, { L.w, L.hdr } } })
  root:label({ x = 4, y = 5, font = BOLD,
               text = driveWord,
               color = driveColour })
  root:label({ x = 0, y = 5, w = L.w - 6, align = RIGHT, font = SMLSIZE,
               text = function()
                 local v = sensor("pack_v")
                 local p = packPct()
                 if v == nil then return linkUp() and "no robot data" or "no telemetry" end
                 return string.format("%.1fV  %.0f%%", v, p or 0)
               end, color = C.dim })
  root:label({ x = 4, y = L.hdr + 6, font = SMLSIZE, color = C.dim,
               text = function()
                 return string.format("%s  guard %s", stateText(), guardText())
               end })
end

-- ---------------------------------------------------------------------------
-- widget interface
-- ---------------------------------------------------------------------------

local function create(zone, opts)
  return { zone = zone, options = opts }
end

local tick

local function update(wgt, opts)
  wgt.options = opts
  if lvgl == nil then return end
  lvgl.clear()

  local zone = wgt.zone
  local w = lvgl.isFullScreen and lvgl.isFullScreen() and LCD_W or zone.w
  local h = lvgl.isFullScreen and lvgl.isFullScreen() and LCD_H or zone.h
  local x = (w == zone.w) and zone.x or 0
  local y = (h == zone.h) and zone.y or 0

  local L = layout(w, h)
  L.appMode = (lvgl.isFullScreen ~= nil) and lvgl.isFullScreen()
  local root = lvgl.box({ x = x, y = y, w = w, h = h, scrollBar = false })
  root:rectangle({ x = 0, y = 0, w = w, h = h, filled = true, color = C.bg })

  -- per-frame heartbeat: EdgeTX re-evaluates property functions every frame
  -- even when it does not call refresh() (outside app mode), so tick() rides
  -- on one. 1x1, background colour: draws nothing.
  root:rectangle({ x = 0, y = 0, w = 1, h = 1, filled = true,
                   color = function() tick(wgt) return C.bg end })

  if L.full then
    buildHeader(root, L)
    buildBattery(root, L)
    buildStats(root, L)
    buildStrip(root, L)
    buildChips(root, L)
    buildRowC(root, L)
    buildWaiting(root, L)
  elseif L.mid then
    buildCompact(root, L)
  else
    buildTiny(root, L)
  end
end

local lastTick = 0

function tick(wgt)
  local now = getTime() * 10
  if now - lastTick < 100 then return end
  lastTick = now
  ann.enabled = (opt(wgt.options, "Sounds", 1) ~= 0)
  optBattAlarm = (opt(wgt.options, "BattAlarm", 1) ~= 0)
  announce()
  driveTimerTick()
  local timerSrc = opt(wgt.options, "TimerSw", 0)
  timerSwTick(timerSrc)
  ledTick(timerSrc == 0)
  if ann.enabled then batteryTick(now) end
end

local function refresh(wgt, event, touchState)
  if lvgl == nil then
    lcd.drawText(wgt.zone.x + 4, wgt.zone.y + 4, "OMNIHUD needs EdgeTX 2.11+", COLOR_THEME_WARNING)
    return
  end
  tick(wgt)
end

local function background(wgt)
  tick(wgt)
end

return {
  name = "OMNI HUD",
  options = options,
  create = create,
  update = update,
  refresh = refresh,
  background = background,
  useLvgl = true,
}
