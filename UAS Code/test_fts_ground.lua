-- =============================================================
-- MODULAR FTS GROUND TEST SCRIPT for ArduPlane
-- Ground test only. Props removed. Motor safety link removed.
-- =============================================================

gcs:send_text(0, "FTS FILE STARTED")

-- =============================================================
-- CONFIG
-- =============================================================

-- IMPORTANT:
-- These are SERVO FUNCTION numbers, not physical output numbers.
-- The script will find the physical SERVO output channel automatically.
-- Check Mission Planner > Servo Output and SERVOx_FUNCTION.

local SERVO_FUNC_AILERON  = 4
local SERVO_FUNC_FLAP     = 2      -- use 2 for Flap, 3 if you actually use Automatic Flaps
local SERVO_FUNC_THROTTLE = 70
local SERVO_FUNC_ELEVATOR = 19
local SERVO_FUNC_RUDDER   = 21

-- RC auxiliary switch options.
-- If pump uses Scripting1 = 300, use Scripting2 = 301 for FTS.
-- Reset uses Scripting3 = 302.
local FTS_SWITCH_OPTION      = 301     -- Scripting2, e.g. RC7_OPTION = 301
local RESET_SWITCH_OPTION    = 302     -- Scripting3, e.g. RC8_OPTION = 302

-- Optional receiver failsafe flag switch.
-- Leave nil for now unless you configure a receiver channel to go HIGH on radio loss.
-- Example later: local RC_LOSS_FLAG_OPTION = 303
local RC_LOSS_FLAG_OPTION    = nil

-- RC loss detection.
-- This watches whether an RC input channel disappears.
-- 1 means RC input channel 1, not SERVO1.
local RC_MONITOR_CH          = 1
local RC_LOSS_TIMEOUT_MS     = 5000

-- Script timing.
local UPDATE_RATE_MS         = 50
local OUTPUT_TIMEOUT_MS      = 200     -- must be longer than UPDATE_RATE_MS
local STARTUP_GRACE_MS       = 10000   -- ignore RC-loss check for first 10s after script starts

-- Enable/disable trigger modules.
local ENABLE_MANUAL_TRIGGER  = true
local ENABLE_RC_LOSS_TRIGGER = true
local ENABLE_GEOFENCE        = false   -- set true later after fence testing
local ENABLE_RESET_SWITCH    = true    -- ground test only; remove/disable for flight version

-- =============================================================
-- FTS OUTPUT COMMANDS
-- Change these after checking real physical direction.
-- =============================================================

local OUTPUTS = {
    {
        name = "Throttle",
        func = SERVO_FUNC_THROTTLE,
        fts_pwm = 1000,     -- motor off
        reset_pwm = 1000,
        required = true
    },
    {
        name = "Elevator",
        func = SERVO_FUNC_ELEVATOR,
        fts_pwm = 2000,     -- expected full nose-up; verify physically
        reset_pwm = 1500,
        required = true
    },
    {
        name = "Aileron",
        func = SERVO_FUNC_AILERON,
        fts_pwm = 2000,     -- expected full right roll; verify physically
        reset_pwm = 1500,
        required = true
    },
    {
        name = "Rudder",
        func = SERVO_FUNC_RUDDER,
        fts_pwm = 2000,     -- expected full right yaw; verify physically
        reset_pwm = 1500,
        required = true
    },
    {
        name = "Flap",
        func = SERVO_FUNC_FLAP,
        fts_pwm = 2000,     -- full deflection; verify physically
        reset_pwm = 1000,
        required = false
    }
}

-- =============================================================
-- STATE
-- =============================================================

local fts_triggered = false
local fts_reason = "None"

local fts_switch = nil
local reset_switch = nil
local rc_loss_flag_switch = nil

local rc_loss_start_ms = nil
local last_rc_loss_state = false
local last_countdown_sec = -1
local fts_output_count = 0

local script_start_ms = 0
local rc_seen_once = false

local fts_switch_armed_after_low = false
local reset_switch_armed_after_low = false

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
-- Safer than directly using millis():tofloat()
-- =============================================================

local function now_ms()
    local ok_float, value_float = pcall(function()
        return millis():tofloat()
    end)

    if ok_float and value_float ~= nil then
        return value_float
    end

    local ok_int, value_int = pcall(function()
        return millis():toint()
    end)

    if ok_int and value_int ~= nil then
        return value_int
    end

    local t = millis()

    if type(t) == "number" then
        return t
    end

    return 0
end

script_start_ms = now_ms()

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

local function reset_outputs()
    for i, out in ipairs(OUTPUTS) do
        set_output_timeout(out, out.reset_pwm, 1000)
    end

    status("Outputs reset/neutral for ground test.")
end

-- =============================================================
-- FTS ACTIONS
-- =============================================================

local function activate_fts(reason)
    if fts_triggered then
        return
    end

    fts_triggered = true
    fts_reason = reason
    fts_output_count = 0

    alert("*** FTS ACTIVATED ***")
    alert("Reason: " .. reason)

    apply_fts_outputs(true)
end

local function reset_fts()
    fts_triggered = false
    fts_reason = "None"
    fts_output_count = 0

    rc_loss_start_ms = nil
    last_rc_loss_state = false
    last_countdown_sec = -1

    reset_outputs()

    status("FTS reset for ground test only. Remove reset feature for flight version.")
end

-- =============================================================
-- SWITCH HELPERS
-- =============================================================

local function switch_is_high(sw)
    if not sw then
        return false
    end

    local pos = sw:get_aux_switch_pos()
    return pos == 2
end

-- =============================================================
-- TRIGGER MODULES
-- Each check returns either nil or a trigger reason string.
-- =============================================================

local function check_manual_trigger()
    if not ENABLE_MANUAL_TRIGGER then
        return nil
    end

    if not fts_switch then
        return nil
    end

    -- Safety for ground testing:
    -- Do not allow FTS to trigger immediately at boot if the switch is already HIGH.
    -- The script must first see the FTS switch LOW, then a later HIGH.
    if not switch_is_high(fts_switch) then
        if not fts_switch_armed_after_low then
            alert("FTS switch seen LOW. Manual FTS trigger is now armed.")
        end

        fts_switch_armed_after_low = true
        return nil
    end

    if not fts_switch_armed_after_low then
        warning("FTS switch is HIGH at startup. Ignoring until switch is moved LOW first.")
        return nil
    end

    return "Manual FTS switch HIGH"
end

local function rc_loss_detected_now()
    -- Do not check RC loss immediately after boot.
    -- Receiver / RC input may need a few seconds to initialize.
    if now_ms() - script_start_ms < STARTUP_GRACE_MS then
        return false, "startup grace period"
    end

    local pwm = rc:get_pwm(RC_MONITOR_CH)

    -- If PWM is present, mark that RC has been seen at least once.
    if pwm ~= nil and pwm ~= false then
        rc_seen_once = true

        -- Optional receiver failsafe flag switch.
        if rc_loss_flag_switch and switch_is_high(rc_loss_flag_switch) then
            return true, "Receiver failsafe flag switch HIGH"
        end

        return false, "RC signal present"
    end

    -- If RC has never been seen after boot, do not trigger FTS yet.
    -- This avoids instant FTS just because receiver was not ready.
    if not rc_seen_once then
        return false, "RC not seen yet after boot"
    end

    return true, "RC input channel " .. tostring(RC_MONITOR_CH) .. " has no PWM"
end

local function check_rc_loss_trigger()
    if not ENABLE_RC_LOSS_TRIGGER then
        return nil
    end

    local lost, detail = rc_loss_detected_now()
    local tnow = now_ms()

    if lost then
        if not last_rc_loss_state then
            warning("RC loss condition detected: " .. detail)
            warning("Starting " .. tostring(RC_LOSS_TIMEOUT_MS / 1000) .. "s countdown.")
            rc_loss_start_ms = tnow
            last_countdown_sec = -1
        end

        last_rc_loss_state = true

        if rc_loss_start_ms == nil then
            rc_loss_start_ms = tnow
        end

        local elapsed_ms = tnow - rc_loss_start_ms
        local remaining_ms = RC_LOSS_TIMEOUT_MS - elapsed_ms

        if remaining_ms < 0 then
            remaining_ms = 0
        end

        local remaining_sec = math.ceil(remaining_ms / 1000)

        if remaining_sec ~= last_countdown_sec then
            last_countdown_sec = remaining_sec

            if remaining_sec > 0 then
                warning("RC loss countdown: " .. tostring(remaining_sec) .. "s remaining")
            end
        end

        if elapsed_ms >= RC_LOSS_TIMEOUT_MS then
            return "RC signal loss > 5 seconds"
        end
    else
        if last_rc_loss_state then
            status("RC signal restored before timeout.")
        end

        last_rc_loss_state = false
        rc_loss_start_ms = nil
        last_countdown_sec = -1
    end

    return nil
end

local function check_geofence_trigger()
    if not ENABLE_GEOFENCE then
        return nil
    end

    -- Future module.
    -- Keep ArduPilot fence parameters configured separately.
    -- This only works if your firmware exposes the fence Lua binding.
    if not fence then
        return nil
    end

    local ok, breaches = pcall(function()
        return fence:get_breaches()
    end)

    if not ok then
        return nil
    end

    if breaches and breaches > 0 then
        return "Geofence breach, bitmask = " .. tostring(breaches)
    end

    return nil
end

local function check_reset_switch()
    if not ENABLE_RESET_SWITCH then
        return
    end

    if not reset_switch then
        return
    end

    -- Same idea: reset switch must be seen LOW first.
    if not switch_is_high(reset_switch) then
        reset_switch_armed_after_low = true
        return
    end

    if not reset_switch_armed_after_low then
        return
    end

    if fts_triggered then
        if fts_switch and switch_is_high(fts_switch) then
            warning("Lower manual FTS switch before reset.")
            return
        end

        reset_fts()
    end
end

-- =============================================================
-- MAIN LOOP
-- =============================================================

function update()
    if fts_triggered then
        apply_fts_outputs(false)
        check_reset_switch()
        return update, UPDATE_RATE_MS
    end

    local reason = nil

    reason = check_manual_trigger()
    if reason then
        activate_fts(reason)
        return update, UPDATE_RATE_MS
    end

    reason = check_rc_loss_trigger()
    if reason then
        activate_fts(reason)
        return update, UPDATE_RATE_MS
    end

    reason = check_geofence_trigger()
    if reason then
        activate_fts(reason)
        return update, UPDATE_RATE_MS
    end

    check_reset_switch()

    return update, UPDATE_RATE_MS
end

-- =============================================================
-- STARTUP
-- =============================================================

alert("=== MODULAR FTS GROUND TEST SCRIPT LOADED ===")
alert("GROUND TEST ONLY. Props removed. Motor safety link removed.")

init_outputs()

fts_switch = rc:find_channel_for_option(FTS_SWITCH_OPTION)
if fts_switch then
    alert("Manual FTS switch FOUND: RCx_OPTION = " .. tostring(FTS_SWITCH_OPTION))
else
    alert("Manual FTS switch NOT FOUND. Set RCx_OPTION = " .. tostring(FTS_SWITCH_OPTION))
end

reset_switch = rc:find_channel_for_option(RESET_SWITCH_OPTION)
if reset_switch then
    alert("Ground-test reset switch FOUND: RCx_OPTION = " .. tostring(RESET_SWITCH_OPTION))
else
    alert("Ground-test reset switch NOT FOUND. Set RCx_OPTION = " .. tostring(RESET_SWITCH_OPTION))
end

if RC_LOSS_FLAG_OPTION ~= nil then
    rc_loss_flag_switch = rc:find_channel_for_option(RC_LOSS_FLAG_OPTION)

    if rc_loss_flag_switch then
        alert("RC-loss flag switch found: RCx_OPTION = " .. tostring(RC_LOSS_FLAG_OPTION))
    else
        alert("RC-loss flag switch not found: RCx_OPTION = " .. tostring(RC_LOSS_FLAG_OPTION))
    end
else
    alert("No receiver failsafe flag switch configured. Using no-PWM RC loss check only.")
end

reset_outputs()

alert("Check Mission Planner Servo Output tab.")
alert("FTS switch HIGH should activate FTS immediately.")
alert("Radio off should start 5s RC-loss countdown only after RC has been seen once.")

return update, UPDATE_RATE_MS