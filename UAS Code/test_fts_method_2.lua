-- =============================================================
-- FTS GROUND TEST SCRIPT for ArduPlane
--
-- Manual FTS:
--   RCx_OPTION = 301
--   LOW  = no manual FTS
--   HIGH = manual FTS active
--
-- Automatic FTS:
--   rc:has_valid_input() false for 5 seconds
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
local SERVO_FUNC_FLAP     = 2
local SERVO_FUNC_THROTTLE = 70
local SERVO_FUNC_ELEVATOR = 19
local SERVO_FUNC_RUDDER   = 21

-- Manual FTS switch.
-- Example: set RC7_OPTION = 301, then use RC7 switch as FTS switch.
local FTS_SWITCH_OPTION = 301

-- Avoid false trigger during Pixhawk/receiver startup.
local STARTUP_GRACE_MS = 8000

-- RC loss trigger time.
local RC_LOSS_TRIGGER_MS = 5000

-- Status message rate while RC is invalid.
local RC_LOSS_STATUS_MS = 1000

-- Script timing.
local UPDATE_RATE_MS    = 50
local OUTPUT_TIMEOUT_MS = 200

-- =============================================================
-- FTS OUTPUT COMMANDS
-- Change these after checking real physical direction.
-- =============================================================

local OUTPUTS = {
    {
        name = "Throttle",
        func = SERVO_FUNC_THROTTLE,
        fts_pwm = 1000,
        required = true
    },
    {
        name = "Elevator",
        func = SERVO_FUNC_ELEVATOR,
        fts_pwm = 2000,
        required = true
    },
    {
        name = "Aileron",
        func = SERVO_FUNC_AILERON,
        fts_pwm = 2000,
        required = true
    },
    {
        name = "Rudder",
        func = SERVO_FUNC_RUDDER,
        fts_pwm = 2000,
        required = true
    },
    {
        name = "Flap",
        func = SERVO_FUNC_FLAP,
        fts_pwm = 2000,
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
    local ok, result = pcall(function()
        return millis():tofloat()
    end)

    if ok and type(result) == "number" and result > 0 then
        return result
    end

    local ok2, result2 = pcall(function()
        return millis():toint()
    end)

    if ok2 and type(result2) == "number" and result2 > 0 then
        return result2
    end

    local t = millis()

    if type(t) == "number" then
        return t
    end

    warning("now_ms() failed. millis() returned type: " .. type(t))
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

    local pos = sw:get_aux_switch_pos()

    -- 0 = LOW
    -- 1 = MIDDLE
    -- 2 = HIGH
    return pos == 2
end

-- =============================================================
-- RC VALID INPUT HELPER
-- =============================================================

local function rc_input_is_valid()
    local ok, result = pcall(function()
        return rc:has_valid_input()
    end)

    if not ok then
        warning("rc:has_valid_input() error: " .. tostring(result))
        return false
    end

    return result == true
end

-- =============================================================
-- RC LOSS HELPER
-- =============================================================

local function rc_loss_detected_now()
    local tnow = now_ms()

    if tnow == 0 then
        warning("Clock unavailable. Skipping RC loss check this cycle.")
        return false, "clock unavailable"
    end

    -- Ignore RC loss during startup grace period.
    if tnow - script_start_ms < STARTUP_GRACE_MS then
        return false, "startup grace period"
    end

    local rc_valid = rc_input_is_valid()

    if rc_valid then
        if not rc_seen_once then
            alert("RC input first seen as VALID using rc:has_valid_input()")
            rc_seen_once = true
        end

        if rc_loss_start_ms ~= nil then
            status("RC input valid again. RC loss timer reset.")
        end

        rc_loss_start_ms = nil
        return false, "RC input valid"
    end

    -- RC input is invalid.

    if not rc_seen_once then
        return false, "RC not yet seen as valid after boot"
    end

    if rc_loss_start_ms == nil then
        rc_loss_start_ms = tnow
        last_rc_loss_status_ms = tnow

        warning("rc:has_valid_input() is FALSE. Starting " ..
            tostring(RC_LOSS_TRIGGER_MS / 1000) .. "s RC-loss timer.")

        return false, "RC loss timer started"
    end

    local elapsed = tnow - rc_loss_start_ms

    if elapsed >= RC_LOSS_TRIGGER_MS then
        return true, "RC input invalid for " .. tostring(math.floor(elapsed)) .. " ms"
    end

    if tnow - last_rc_loss_status_ms >= RC_LOSS_STATUS_MS then
        last_rc_loss_status_ms = tnow

        local remaining = RC_LOSS_TRIGGER_MS - elapsed

        warning("RC invalid for " .. tostring(math.floor(elapsed)) ..
            "ms; FTS in " .. tostring(math.ceil(remaining / 1000)) .. "s.")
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
    local rc_ok, rc_loss_trigger, rc_reason = pcall(rc_loss_detected_now)

    if not rc_ok then
        warning("RC loss check error: " .. tostring(rc_loss_trigger))
        rc_loss_trigger = false
        rc_reason = "RC loss check error"
    end

    if rc_loss_trigger and not rc_loss_fts_latched then
        rc_loss_fts_latched = true
        alert("*** RC LOSS > 5s: FTS LATCHED ***")
        alert("Reason: " .. tostring(rc_reason))
        alert("Reboot Pixhawk to clear RC loss latch.")
        fts_output_count = 0
    end

    -- FTS active if manual switch HIGH or RC loss has latched.
    local fts_active = fts_high or rc_loss_fts_latched

    if fts_active then
        if fts_high and not last_fts_high then
            alert("*** FTS SWITCH HIGH: FTS ACTIVE ***")
            fts_output_count = 0
        end

        apply_fts_outputs(false)

    else
        -- No FTS active. Do not command outputs.
        -- Normal ArduPilot/RC outputs resume after OUTPUT_TIMEOUT_MS expires.
        if last_fts_high then
            alert("*** FTS SWITCH LOW: FTS RELEASED ***")
            status("Normal ArduPilot/RC outputs should resume.")
            fts_output_count = 0
        end
    end

    if last_fts_high and not fts_high and rc_loss_fts_latched then
        warning("Manual FTS switch is LOW, but RC-loss FTS remains latched. Reboot to clear.")
    end

    last_fts_high = fts_high

    return update, UPDATE_RATE_MS
end

-- =============================================================
-- STARTUP
-- =============================================================

alert("=== FTS GROUND TEST SCRIPT LOADED ===")
alert("GROUND TEST ONLY. Props removed. Motor safety link removed.")
alert("Manual FTS: RCx_OPTION 301; LOW = normal, HIGH = FTS.")

init_outputs()

fts_switch = rc:find_channel_for_option(FTS_SWITCH_OPTION)

if fts_switch then
    alert("FTS switch FOUND: RCx_OPTION = " .. tostring(FTS_SWITCH_OPTION))
else
    alert("FTS switch NOT FOUND. Set one RCx_OPTION = " .. tostring(FTS_SWITCH_OPTION))
end

script_start_ms = now_ms()

if script_start_ms == 0 then
    warning("CLOCK ERROR: script_start_ms = 0. RC loss timing may not work.")
else
    status("Clock OK: script_start_ms = " .. tostring(math.floor(script_start_ms)) .. "ms")
end

alert("RC-loss FTS enabled using rc:has_valid_input().")
alert("FTS triggers after " .. tostring(RC_LOSS_TRIGGER_MS / 1000) ..
    "s of invalid RC input.")
alert("Startup grace period: " .. tostring(STARTUP_GRACE_MS / 1000) .. "s.")
alert("RC-loss FTS is latched until Pixhawk reboot.")
alert("Switch LOW = normal control. Switch HIGH = manual FTS active.")

return update, UPDATE_RATE_MS