-- =============================================================
-- SIMPLE FTS SWITCH TEST SCRIPT for ArduPlane
-- One switch only:
-- RCx_OPTION = 301
-- LOW  = no FTS
-- HIGH = FTS active
--
-- Ground test only. Props removed. Motor safety link removed.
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

-- One FTS switch only.
-- Example: set RC7_OPTION = 301, then use RC7 switch as FTS switch.
local FTS_SWITCH_OPTION = 301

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
-- MAIN LOOP
-- =============================================================

function update()
    if not fts_switch then
        return update, UPDATE_RATE_MS
    end

    local fts_high = switch_is_high(fts_switch)

    if fts_high then
        -- HIGH = FTS active
        if not last_fts_high then
            alert("*** FTS SWITCH HIGH: FTS ACTIVE ***")
            fts_output_count = 0
        end

        apply_fts_outputs(false)
    else
        -- LOW = no FTS
        -- Do not command any outputs here.
        -- This lets normal ArduPilot/RC control resume after the timeout expires.
        if last_fts_high then
            alert("*** FTS SWITCH LOW: FTS RELEASED ***")
            status("Normal ArduPilot/RC outputs should resume.")
            fts_output_count = 0
        end
    end

    last_fts_high = fts_high

    return update, UPDATE_RATE_MS
end

-- =============================================================
-- STARTUP
-- =============================================================

alert("=== SIMPLE ONE-SWITCH FTS TEST SCRIPT LOADED ===")
alert("GROUND TEST ONLY. Props removed. Motor safety link removed.")
alert("Logic: RCx_OPTION 301 LOW = no FTS, HIGH = FTS active.")

init_outputs()

fts_switch = rc:find_channel_for_option(FTS_SWITCH_OPTION)

if fts_switch then
    alert("FTS switch FOUND: RCx_OPTION = " .. tostring(FTS_SWITCH_OPTION))
else
    alert("FTS switch NOT FOUND. Set one RCx_OPTION = " .. tostring(FTS_SWITCH_OPTION))
end

alert("Check Mission Planner Servo Output tab.")
alert("Switch LOW should allow normal control.")
alert("Switch HIGH should force FTS outputs.")

return update, UPDATE_RATE_MS