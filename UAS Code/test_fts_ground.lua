-- =============================================================
-- FTS GROUND TEST SCRIPT for ArduPlane
--
-- Manual FTS:
--   RCx_OPTION = 301
--   LOW  = no manual FTS
--   HIGH = manual FTS active
--
-- Automatic FTS:
--   RC signal loss on monitored RC channel for 5 seconds
--
-- Ground test only:
--   Props removed.
--   Motor safety link removed.
--   Aircraft restrained.
-- =============================================================

gcs:send_text(0, "FTS FILE STARTED")

-- =============================================================
-- CONFIG
-- =============================================================

-- These are SERVO FUNCTION numbers, not physical SERVO output numbers.
-- The script will find the physical output channel automatically.
-- Check Mission Planner > Servo Output and SERVOx_FUNCTION.

local SERVO_FUNC_AILERON  = 4
local SERVO_FUNC_FLAP     = 2      -- use 2 for Flap, 3 if you actually use Automatic Flaps
local SERVO_FUNC_THROTTLE = 70
local SERVO_FUNC_ELEVATOR = 19
local SERVO_FUNC_RUDDER   = 21

-- One manual FTS switch.
-- Example: set RC7_OPTION = 301, then use RC7 switch as FTS switch.
local FTS_SWITCH_OPTION = 301

-- RC-loss FTS trigger.
-- RC channels are indexed from 1:
-- 1 = roll/aileron
-- 2 = pitch/elevator
-- 3 = throttle
-- 4 = yaw/rudder
local RC_MONITOR_CH = 9

-- Avoid false trigger during Pixhawk/receiver startup.
local STARTUP_GRACE_MS = 8000

-- Competition-style RC-loss trigger time.
local RC_LOSS_TRIGGER_MS = 5000

-- Status message rate while RC is missing (milliseconds).
local RC_LOSS_STATUS_MS = 1000

-- Script timing.
local UPDATE_RATE_MS    = 50
local OUTPUT_TIMEOUT_MS = 200      -- must be longer than UPDATE_RATE_MS

-- =============================================================
-- FTS OUTPUT COMMANDS
-- Change these after checking real physical direction.
-- =============================================================

local OUTPUTS = {
    {
        name = "Throttle",
        func = SERVO_FUNC_THROTTLE,
        fts_pwm = 1000,     -- motor off
        required = true
    },
    {
        name = "Elevator",
        func = SERVO_FUNC_ELEVATOR,
        fts_pwm = 2000,     -- expected full nose-up; verify physically
        required = true
    },
    {
        name = "Aileron",
        func = SERVO_FUNC_AILERON,
        fts_pwm = 2000,     -- expected full right roll; verify physically
        required = true
    },
    {
        name = "Rudder",
        func = SERVO_FUNC_RUDDER,
        fts_pwm = 2000,     -- expected full right yaw; verify physically
        required = true
    },
    {
        name = "Flap",
        func = SERVO_FUNC_FLAP,
        fts_pwm = 2000,     -- full flap deflection; verify physically
        required = false
    }
}

-- =============================================================
-- STATE
-- =============================================================

local fts_switch        = nil
local last_fts_high     = false
local fts_output_count  = 0

local script_start_ms       = 0
local rc_seen_once          = false
local rc_loss_start_ms      = nil
local rc_loss_fts_latched   = false
local last_rc_loss_status_ms = 0

-- =============================================================
-- LOGGING
-- =============================================================

local function status(msg)
    gcs:send_text(5, "FTS TEST: " .. msg)
end

local function warning(msg)
    gcs:send_text(2, "FTS TEST WARNING: " .. msg)
end

local function alert(msg)
    gcs:send_text(0, "FTS TEST ALERT: " .. msg)
end

-- =============================================================
-- TIME HELPER
-- FIX: millis() may return either a userdata object or a plain
-- Lua number depending on firmware version.
-- Calling :tofloat() on a plain number crashes silently and
-- returns 0, which breaks the entire RC loss timer.
-- This version handles both cases safely using pcall.
-- =============================================================

local function now_ms()
    -- Try userdata path first (most firmware versions)
    local ok, result = pcall(function()
        return millis():tofloat()
    end)
    if ok and type(result) == "number" and result > 0 then
        return result
    end

    -- Try toint() as fallback
    local ok2, result2 = pcall(function()
        return millis():toint()
    end)
    if ok2 and type(result2) == "number" and result2 > 0 then
        return result2
    end

    -- Final fallback: millis() returns a plain number directly
    local t = millis()
    if type(t) == "number" then
        return t
    end

    -- Should never reach here — log a warning if it does
    warning("now_ms() fallback failed — millis() returned unexpected type: " .. type(t))
    return 0
end

-- =============================================================
-- OUTPUT HELPERS
-- =============================================================

local function channel_valid(ch)
    return ch ~= nil and ch ~= false
end

local function init_outputs()
    for i, out in ipairs(OUTPUTS) do
        out.chan = SRV_Channels:find_channel(out.func)

        if channel_valid(out.chan) then
            status(out.name .. " function " .. tostring(out.func) ..
                " found on SERVO" .. tostring(out.chan + 1))
        else
            local msg = out.name .. " function " .. tostring(out.func) ..
                " not found in SERVOx_FUNCTION"

            if out.required then
                warning(msg .. " - REQUIRED")
            else
                warning(msg .. " - optional output skipped")
            end
        end
    end
end

local function set_output_timeout(out, pwm, timeout_ms)
    if channel_valid(out.chan) then
        SRV_Channels:set_output_pwm_chan_timeout(out.chan, pwm, timeout_ms)
    end
end

local function apply_fts_outputs(verbose)
    for i, out in ipairs(OUTPUTS) do
        set_output_timeout(out, out.fts_pwm, OUTPUT_TIMEOUT_MS)
    end

    fts_output_count = fts_output_count + 1

    if verbose or fts_output_count == 1 then
        alert("*** FTS OUTPUTS APPLIED ***")

        for i, out in ipairs(OUTPUTS) do
            if channel_valid(out.chan) then
                status(out.name .. " SERVO" .. tostring(out.chan + 1) ..
                    " -> " .. tostring(out.fts_pwm))
            end
        end

        warning("Verify: motor off, elevator nose-up, aileron right, rudder right, flap full.")
    end

    if fts_output_count % 100 == 0 then
        warning("FTS still active; outputs are being held.")
    end
end

-- =============================================================
-- SWITCH HELPER
-- =============================================================

local function switch_is_high(sw)
    if not sw then
        return false
    end

    -- get_aux_switch_pos() returns:
    -- 0 = LOW, 1 = MIDDLE, 2 = HIGH
    local pos = sw:get_aux_switch_pos()
    return pos == 2
end

-- =============================================================
-- RC LOSS HELPER
--
-- FIX: Added explicit now_ms() validity check before using it
-- for timing. If now_ms() returns 0 (failed), the elapsed time
-- calculation would be wrong and FTS would either never fire or
-- fire instantly. The validity check prevents both failure modes.
-- =============================================================

local function rc_loss_detected_now()
    local tnow = now_ms()

    -- FIX: Validate that now_ms() returned a real value.
    -- If it returned 0, timing is broken — skip RC loss check
    -- entirely this cycle rather than making wrong decisions.
    if tnow == 0 then
        warning("now_ms() returned 0 — clock unavailable, skipping RC loss check this cycle")
        return false, "clock unavailable"
    end

    -- Do not check RC loss during startup grace period.
    -- Gives receiver time to initialise before we start monitoring.
    if tnow - script_start_ms < STARTUP_GRACE_MS then
        return false, "startup grace period"
    end

    local pwm = rc:get_pwm(RC_MONITOR_CH)

    -- RC PWM is present — signal is good.
    if pwm ~= nil and pwm ~= false then
        if not rc_seen_once then
            -- First time we see valid RC signal — log it and mark as seen.
            status("RC first seen on channel " .. tostring(RC_MONITOR_CH) ..
                ", PWM = " .. tostring(pwm))
            rc_seen_once = true
        end

        -- Signal is back — reset the loss timer.
        if rc_loss_start_ms ~= nil then
            status("RC signal restored. Loss timer reset.")
        end

        rc_loss_start_ms = nil
        return false, "RC signal present"
    end

    -- PWM is nil or false — signal is missing.

    -- Do not trigger if RC has never been seen since boot.
    -- Avoids false trigger if receiver is still initialising.
    if not rc_seen_once then
        return false, "RC not yet seen after boot"
    end

    -- First moment RC disappears — start the loss timer.
    if rc_loss_start_ms == nil then
        rc_loss_start_ms = tnow
        last_rc_loss_status_ms = tnow

        warning("RC PWM missing on channel " .. tostring(RC_MONITOR_CH) ..
            ". Starting " .. tostring(RC_LOSS_TRIGGER_MS / 1000) .. "s RC-loss timer.")

        return false, "RC loss timer started"
    end

    -- Timer is running — calculate elapsed time.
    local elapsed = tnow - rc_loss_start_ms

    -- Trigger FTS if loss has persisted long enough.
    if elapsed >= RC_LOSS_TRIGGER_MS then
        return true, "RC signal lost for " .. tostring(math.floor(elapsed)) .. " ms"
    end

    -- Periodic status message so operator knows countdown is running.
    if tnow - last_rc_loss_status_ms >= RC_LOSS_STATUS_MS then
        last_rc_loss_status_ms = tnow

        local remaining = RC_LOSS_TRIGGER_MS - elapsed
        warning("RC missing for " .. tostring(math.floor(elapsed)) ..
            "ms — FTS in " .. tostring(math.ceil(remaining / 1000)) .. "s")
    end

    return false, "RC loss timing in progress"
end

-- =============================================================
-- MAIN LOOP
-- =============================================================

function update()
    local fts_high = false

    -- Manual FTS switch check.
    if fts_switch then
        fts_high = switch_is_high(fts_switch)
    end

    -- RC-loss check.
    -- FIX: Wrapped in pcall so if rc_loss_detected_now() errors for
    -- any reason, the rest of the script keeps running rather than
    -- silently stopping the update loop.
    local rc_ok, rc_loss_trigger, rc_reason = pcall(rc_loss_detected_now)

    if not rc_ok then
        -- rc_loss_detected_now() itself threw an error
        warning("RC loss check error: " .. tostring(rc_loss_trigger))
        rc_loss_trigger = false
    end

    if rc_loss_trigger and not rc_loss_fts_latched then
        rc_loss_fts_latched = true
        alert("*** RC LOSS > 5s: FTS LATCHED ***")
        alert("Reason: " .. tostring(rc_reason))
        alert("Reboot FC to clear RC loss latch.")
        fts_output_count = 0
    end

    -- FTS is active if manual switch is HIGH OR RC loss has latched.
    -- Note: RC loss latch is permanent until reboot.
    -- Note: Manual switch latch is NOT permanent — lowering switch releases it.
    local fts_active = fts_high or rc_loss_fts_latched

    if fts_active then
        -- Log transition from inactive to active on manual switch
        if fts_high and not last_fts_high then
            alert("*** FTS SWITCH HIGH: FTS ACTIVE ***")
            fts_output_count = 0
        end

        apply_fts_outputs(false)

    else
        -- FTS not active — do not command outputs.
        -- ArduPlane resumes normal control after OUTPUT_TIMEOUT_MS expires.
        if last_fts_high then
            alert("*** FTS SWITCH LOW: FTS RELEASED ***")
            status("Normal ArduPilot/RC outputs should resume.")
            fts_output_count = 0
        end
    end

    -- Warn if manual switch is lowered but RC loss latch is still held.
    if last_fts_high and not fts_high and rc_loss_fts_latched then
        warning("FTS switch is LOW but RC-loss FTS remains latched. Reboot to clear.")
    end

    last_fts_high = fts_high

    return update, UPDATE_RATE_MS
end

-- =============================================================
-- STARTUP
-- =============================================================

alert("=== FTS GROUND TEST SCRIPT LOADED ===")
alert("GROUND TEST ONLY. Props removed. Motor safety link removed.")
alert("Manual FTS: RCx_OPTION 301 — LOW = no FTS, HIGH = FTS active.")

init_outputs()

fts_switch = rc:find_channel_for_option(FTS_SWITCH_OPTION)

if fts_switch then
    alert("FTS switch FOUND: RCx_OPTION = " .. tostring(FTS_SWITCH_OPTION))
else
    alert("FTS switch NOT FOUND. Set one RCx_OPTION = " .. tostring(FTS_SWITCH_OPTION))
end

-- FIX: Set script_start_ms AFTER now_ms() has been defined and
-- validated. Previously this was set before now_ms() was defined
-- in some versions, which could result in script_start_ms = 0
-- and the grace period check never working correctly.
script_start_ms = now_ms()

-- Confirm clock is working at startup — if this shows 0 there is
-- a firmware compatibility issue with millis() on this hardware.
if script_start_ms == 0 then
    warning("CLOCK ERROR: script_start_ms = 0. now_ms() is not working.")
    warning("RC loss timing will not function correctly.")
    warning("Check firmware version compatibility with millis() Lua binding.")
else
    status("Clock OK: script_start_ms = " .. tostring(math.floor(script_start_ms)) .. "ms")
end

alert("RC-loss FTS enabled.")
alert("Monitoring RC channel " .. tostring(RC_MONITOR_CH) ..
    " — FTS triggers after " .. tostring(RC_LOSS_TRIGGER_MS / 1000) .. "s loss.")
alert("Startup grace period: " .. tostring(STARTUP_GRACE_MS / 1000) ..
    "s — RC loss ignored until then.")
alert("Switch LOW = normal control. Switch HIGH = FTS active.")
alert("RC-loss FTS is permanent until reboot. Manual FTS releases on switch LOW.")

return update, UPDATE_RATE_MS