-- =============================================================
-- FTS GROUND TEST SCRIPT for ArduPlane
-- Ground test only. Props removed.
-- =============================================================

-- =====================================================
-- CONFIGURATION
-- These are SERVO FUNCTION numbers, not physical pin numbers.
-- They must match the SERVOx_FUNCTION values in Mission Planner.
-- =====================================================

local SERVO_FUNC_THROTTLE = 70   -- Throttle
local SERVO_FUNC_ELEVATOR = 19   -- Elevator
local SERVO_FUNC_AILERON  = 4    -- Aileron
local SERVO_FUNC_RUDDER   = 21   -- Rudder

-- Use 2 if your flap output uses SERVOx_FUNCTION = 2.
-- Use 3 only if your aircraft actually uses Automatic Flaps.
local SERVO_FUNC_FLAP     = 2    -- Flap

-- RC switch options
-- Example: set RC7_OPTION = 300 for FTS trigger
-- Example: set RC6_OPTION = 302 for reset switch
local FTS_SWITCH_OPTION   = 300  -- Scripting1
local RESET_SWITCH_OPTION = 302  -- Scripting3, ground test reset only

-- RC-loss timer
local RC_LOSS_TIMEOUT_MS = 5000
local UPDATE_RATE_MS     = 100

-- =====================================================
-- FTS PWM VALUES
-- Change these after checking actual physical direction.
-- =====================================================

local FTS_THROTTLE_PWM = 1000    -- motor off
local FTS_ELEVATOR_PWM = 2000    -- expected nose-up
local FTS_AILERON_PWM  = 2000    -- expected roll-right
local FTS_RUDDER_PWM   = 2000    -- expected yaw-right
local FTS_FLAP_PWM     = 2000    -- full deflection

-- Neutral / reset values for ground testing only
local RESET_THROTTLE_PWM = 1000
local RESET_ELEVATOR_PWM = 1500
local RESET_AILERON_PWM  = 1500
local RESET_RUDDER_PWM   = 1500
local RESET_FLAP_PWM     = 1000

-- =====================================================
-- STATE
-- =====================================================

local fts_triggered      = false
local fts_switch         = nil
local reset_switch       = nil
local rc_loss_elapsed_ms = 0
local last_rc_ok         = true
local last_countdown     = -1
local fts_output_count   = 0

-- =====================================================
-- LOGGING
-- =====================================================

local function status(msg)
    gcs:send_text(5, "FTS TEST: " .. msg)
end

local function warning(msg)
    gcs:send_text(2, "FTS TEST WARNING: " .. msg)
end

local function alert(msg)
    gcs:send_text(0, "FTS TEST ALERT: " .. msg)
end

-- =====================================================
-- OUTPUT HELPERS
-- =====================================================

local function set_output(func, pwm)
    SRV_Channels:set_output_pwm(func, pwm)
end

local function apply_FTS_outputs(verbose)
    set_output(SERVO_FUNC_THROTTLE, FTS_THROTTLE_PWM)
    set_output(SERVO_FUNC_ELEVATOR, FTS_ELEVATOR_PWM)
    set_output(SERVO_FUNC_AILERON,  FTS_AILERON_PWM)
    set_output(SERVO_FUNC_RUDDER,   FTS_RUDDER_PWM)
    set_output(SERVO_FUNC_FLAP,     FTS_FLAP_PWM)

    fts_output_count = fts_output_count + 1

    if verbose or fts_output_count == 1 then
        status("FTS outputs applied:")
        status("  Throttle func " .. SERVO_FUNC_THROTTLE .. " -> " .. FTS_THROTTLE_PWM)
        status("  Elevator func " .. SERVO_FUNC_ELEVATOR .. " -> " .. FTS_ELEVATOR_PWM)
        status("  Aileron  func " .. SERVO_FUNC_AILERON  .. " -> " .. FTS_AILERON_PWM)
        status("  Rudder   func " .. SERVO_FUNC_RUDDER   .. " -> " .. FTS_RUDDER_PWM)
        status("  Flap     func " .. SERVO_FUNC_FLAP     .. " -> " .. FTS_FLAP_PWM)
        status("Verify actual surface directions physically.")
    end

    if fts_output_count % 50 == 0 then
        warning("FTS still active, outputs held.")
    end
end

local function reset_outputs()
    set_output(SERVO_FUNC_THROTTLE, RESET_THROTTLE_PWM)
    set_output(SERVO_FUNC_ELEVATOR, RESET_ELEVATOR_PWM)
    set_output(SERVO_FUNC_AILERON,  RESET_AILERON_PWM)
    set_output(SERVO_FUNC_RUDDER,   RESET_RUDDER_PWM)
    set_output(SERVO_FUNC_FLAP,     RESET_FLAP_PWM)
end

-- =====================================================
-- FTS ACTIONS
-- =====================================================

local function activate_FTS(reason)
    if fts_triggered then
        return
    end

    fts_triggered = true
    fts_output_count = 0

    alert("*** FTS ACTIVATED ***")
    alert("Reason: " .. reason)
    status("Applying motor-off and full-control-deflection outputs.")
    apply_FTS_outputs(true)
end

local function reset_FTS()
    fts_triggered = false
    rc_loss_elapsed_ms = 0
    last_rc_ok = true
    last_countdown = -1
    fts_output_count = 0

    reset_outputs()
    status("FTS reset for ground test. Remove reset feature for flight version.")
end

-- =====================================================
-- CHECKS
-- =====================================================

local function check_manual_trigger()
    if not fts_switch then
        return
    end

    local pos = fts_switch:get_aux_switch_pos()

    if pos == 2 then
        activate_FTS("Manual FTS switch HIGH")
    end
end

local function check_reset_switch()
    if not reset_switch then
        return
    end

    local pos = reset_switch:get_aux_switch_pos()

    if pos == 2 and fts_triggered then
        reset_FTS()
    end
end

local function check_RC_loss()
    -- Ground-test approximation only.
    -- Some receivers still output PWM during failsafe, so verify this carefully.
    local pwm = rc:get_pwm(1)

    if not pwm or pwm == false then
        if last_rc_ok then
            warning("RC signal appears lost. Starting 5s countdown.")
            last_rc_ok = false
            rc_loss_elapsed_ms = 0
            last_countdown = -1
        end

        rc_loss_elapsed_ms = rc_loss_elapsed_ms + UPDATE_RATE_MS

        local remaining_ms = RC_LOSS_TIMEOUT_MS - rc_loss_elapsed_ms
        if remaining_ms < 0 then
            remaining_ms = 0
        end

        local remaining_sec = math.floor((remaining_ms + 999) / 1000)

        if remaining_sec ~= last_countdown then
            last_countdown = remaining_sec
            if remaining_sec > 0 then
                warning("RC loss countdown: " .. remaining_sec .. "s remaining")
            end
        end

        if rc_loss_elapsed_ms >= RC_LOSS_TIMEOUT_MS then
            activate_FTS("RC signal loss > 5 seconds")
        end
    else
        if not last_rc_ok then
            status("RC signal restored before timeout.")
        end

        last_rc_ok = true
        rc_loss_elapsed_ms = 0
        last_countdown = -1
    end
end

local function check_geofence()
    -- This depends on whether your firmware exposes the fence binding to Lua.
    -- Still configure ArduPilot geofence/failsafe parameters separately.
    if not fence then
        return
    end

    local breaches = fence:get_breaches()

    if breaches and breaches > 0 then
        activate_FTS("Geofence breach, bitmask = " .. breaches)
    end
end

-- =====================================================
-- MAIN LOOP
-- =====================================================

function update()
    if fts_triggered then
        apply_FTS_outputs(false)
        check_reset_switch()
    else
        check_manual_trigger()
        check_RC_loss()
        check_geofence()
        check_reset_switch()
    end

    return update, UPDATE_RATE_MS
end

-- =====================================================
-- STARTUP
-- =====================================================

status("=== FTS GROUND TEST SCRIPT LOADED ===")
status("GROUND TEST ONLY. Props must be removed.")

fts_switch = rc:find_channel_for_option(FTS_SWITCH_OPTION)
if fts_switch then
    status("FTS trigger switch found, option " .. FTS_SWITCH_OPTION)
else
    warning("FTS trigger switch not found. Set RCx_OPTION = " .. FTS_SWITCH_OPTION)
end

reset_switch = rc:find_channel_for_option(RESET_SWITCH_OPTION)
if reset_switch then
    status("Reset switch found, option " .. RESET_SWITCH_OPTION)
else
    status("No reset switch found. Reboot to reset after FTS trigger.")
end

reset_outputs()

status("Initial outputs set to reset/neutral values.")
status("Check Mission Planner Servo Output tab.")
status("Flip FTS switch HIGH to test.")

return update, UPDATE_RATE_MS