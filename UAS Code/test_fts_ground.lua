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
local RC_MONITOR_CH = 3

-- Avoid false trigger during Pixhawk/receiver startup.
local STARTUP_GRACE_MS = 8000

-- Competition-style RC-loss trigger time.
local RC_LOSS_TRIGGER_MS = 5000

-- Status message rate while RC is missing.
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

local fts_switch = nil
local last_fts_high = false
local fts_output_count = 0

local script_start_ms = 0
local rc_seen_once = false
local rc_loss_start_ms = nil
local rc_loss_fts_latched = false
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
-- =============================================================

local function now_ms()
    -- millis() returns uint32_t, so convert it to a normal Lua number.
    return millis():tofloat()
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

    local pos = sw:get_aux_switch_pos()

    -- ArduPilot aux switch position:
    -- 0 = LOW
    -- 1 = MIDDLE
    -- 2 = HIGH
    return pos == 2
end

-- =============================================================
-- RC LOSS HELPER
-- =============================================================

local function rc_loss_detected_now()
    local tnow = now_ms()

    -- Do not check RC loss immediately after boot.
    if tnow - script_start_ms < STARTUP_GRACE_MS then
        return false, "startup grace period"
    end

    local pwm = rc:get_pwm(RC_MONITOR_CH)

    -- RC PWM exists.
    if pwm ~= nil and pwm ~= false then
        if not rc_seen_once then
            status("RC first seen on channel " .. tostring(RC_MONITOR_CH) ..
                ", PWM = " .. tostring(pwm))
        end

        rc_seen_once = true
        rc_loss_start_ms = nil
        return false, "RC signal present"
    end

    -- Avoid triggering FTS if RC was never detected after boot.
    if not rc_seen_once then
        return false, "RC not seen yet after boot"
    end

    -- First moment RC disappears.
    if rc_loss_start_ms == nil then
        rc_loss_start_ms = tnow
        last_rc_loss_status_ms = tnow

        warning("RC PWM missing on channel " .. tostring(RC_MONITOR_CH) ..
            ". Starting 5s RC-loss timer.")

        return false, "RC loss timer started"
    end

    local elapsed = tnow - rc_loss_start_ms

    -- RC missing for long enough: trigger FTS.
    if elapsed >= RC_LOSS_TRIGGER_MS then
        return true, "RC signal lost for " .. tostring(math.floor(elapsed)) .. " ms"
    end

    -- Periodic countdown/status message.
    if tnow - last_rc_loss_status_ms >= RC_LOSS_STATUS_MS then
        last_rc_loss_status_ms = tnow

        warning("RC missing for " .. tostring(math.floor(elapsed)) ..
            " ms; FTS triggers at " .. tostring(RC_LOSS_TRIGGER_MS) .. " ms.")
    end

    return false, "RC loss timing"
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
    local rc_loss_trigger, rc_reason = rc_loss_detected_now()

    if rc_loss_trigger and not rc_loss_fts_latched then
        rc_loss_fts_latched = true
        alert("*** RC LOSS > 5s: FTS LATCHED ***")
        warning(rc_reason)
        fts_output_count = 0
    end

    -- FTS is active if:
    -- 1. Manual FTS switch is HIGH, or
    -- 2. RC-loss FTS has latched.
    local fts_active = fts_high or rc_loss_fts_latched

    if fts_active then
        if fts_high and not last_fts_high then
            alert("*** FTS SWITCH HIGH: FTS ACTIVE ***")
            fts_output_count = 0
        end

        apply_fts_outputs(false)
    else
        -- No FTS active. Do not command outputs.
        -- Normal ArduPilot/RC control should resume after timeout expires.
        if last_fts_high then
            alert("*** FTS SWITCH LOW: FTS RELEASED ***")
            status("Normal ArduPilot/RC outputs should resume.")
            fts_output_count = 0
        end
    end

    -- If RC-loss latched, switching manual FTS low does not clear it.
    if last_fts_high and not fts_high and rc_loss_fts_latched then
        warning("FTS switch is LOW, but RC-loss FTS remains latched.")
    end

    last_fts_high = fts_high

    return update, UPDATE_RATE_MS
end

-- =============================================================
-- STARTUP
-- =============================================================

alert("=== FTS GROUND TEST SCRIPT LOADED ===")
alert("GROUND TEST ONLY. Props removed. Motor safety link removed.")
alert("Manual FTS: RCx_OPTION 301 LOW = no FTS, HIGH = FTS active.")

init_outputs()

fts_switch = rc:find_channel_for_option(FTS_SWITCH_OPTION)

if fts_switch then
    alert("FTS switch FOUND: RCx_OPTION = " .. tostring(FTS_SWITCH_OPTION))
else
    alert("FTS switch NOT FOUND. Set one RCx_OPTION = " .. tostring(FTS_SWITCH_OPTION))
end

script_start_ms = now_ms()

alert("RC-loss FTS enabled.")
alert("Monitoring RC input channel " .. tostring(RC_MONITOR_CH) ..
    "; FTS triggers after " .. tostring(RC_LOSS_TRIGGER_MS) .. " ms loss.")

alert("Check Mission Planner Servo Output tab.")
alert("Switch LOW should allow normal control.")
alert("Switch HIGH should force FTS outputs.")
alert("If RC-loss FTS latches, reboot Pixhawk to clear it.")

return update, UPDATE_RATE_MS