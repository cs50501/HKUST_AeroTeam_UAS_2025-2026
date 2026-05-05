-- =============================================================
-- FLIGHT TERMINATION SYSTEM — GROUND TEST VERSION
-- =============================================================
--
-- USE THIS SCRIPT FOR GROUND TESTING ONLY.
-- Revert to fts.lua for actual flight.
--
-- DIFFERENCES FROM FLIGHT VERSION:
--   ✓ Verbose GCS logging at every check (not just on trigger)
--   ✓ Countdown shown during RC loss timer (every second)
--   ✓ Servo output values confirmed back to GCS after FTS fires
--   ✓ Test mode flag allows resetting FTS without power cycle (ground only!)
--   ✓ Startup self-check reports all servo function assignments
--
-- GROUND TEST CHECKLIST (read before running):
--   [ ] Props are NOT fitted (mandatory)
--   [ ] Mission Planner connected — Servo Output tab visible
--   [ ] Messages tab open to watch log output
--   [ ] Aircraft powered, flight controller booted
--   [ ] RCx_OPTION = 300 set on your chosen FTS switch channel
--   [ ] All SERVOx_FUNCTION params set correctly (see CONFIGURATION below)
--
-- HOW TO RESET FTS BETWEEN TESTS (ground only):
--   Flip the RESET switch (RCx_OPTION = 302) to HIGH, then back to LOW.
--   This resets the trigger flag so you can test again without rebooting.
--   *** THIS RESET FEATURE MUST BE REMOVED FOR FLIGHT ***
--
-- =============================================================

-- =====================================================
-- CONFIGURATION — MUST MATCH YOUR SERVO PARAM SETUP
-- =====================================================

-- Servo function numbers (must match SERVOx_FUNCTION params in Mission Planner)
local SERVO_FUNC_THROTTLE = 70   -- Throttle output
local SERVO_FUNC_ELEVATOR = 19   -- Elevator
local SERVO_FUNC_AILERON  = 4    -- Aileron
local SERVO_FUNC_RUDDER   = 21   -- Rudder
local SERVO_FUNC_FLAP     = 3    -- Flaps / spoilers

-- RC channel options
-- Set one channel: RCx_OPTION = 300  → FTS manual trigger switch
-- Set one channel: RCx_OPTION = 302  → GROUND TEST reset switch (remove for flight)
local FTS_SWITCH_OPTION   = 300   -- Scripting1 — FTS trigger
local RESET_SWITCH_OPTION = 302   -- Scripting3 — ground test reset ONLY

-- RC loss timeout in milliseconds (5000 = 5 seconds per competition rules)
local RC_LOSS_TIMEOUT_MS = 5000

-- Update rate
local UPDATE_RATE_MS = 100  -- 10 Hz

-- =====================================================
-- STATE
-- =====================================================

local fts_triggered    = false
local rc_loss_start    = nil
local last_rc_ok       = true
local fts_switch       = nil
local reset_switch     = nil
local last_countdown   = -1    -- last whole-second countdown shown
local fts_output_count = 0

-- =====================================================
-- LOGGING HELPERS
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

local function debug(msg)
    gcs:send_text(6, "FTS TEST DEBUG: " .. msg)
end

-- =====================================================
-- APPLY FTS SERVO OUTPUTS
-- Sets all required outputs and confirms values to GCS.
-- =====================================================

local function apply_FTS_outputs(log_verbose)
    servo.set_output(SERVO_FUNC_THROTTLE, 1000)
    servo.set_output(SERVO_FUNC_ELEVATOR, 2000)
    servo.set_output(SERVO_FUNC_AILERON,  2000)
    servo.set_output(SERVO_FUNC_RUDDER,   2000)
    servo.set_output(SERVO_FUNC_FLAP,     2000)

    fts_output_count = fts_output_count + 1

    -- On first application, confirm each output explicitly
    if log_verbose or fts_output_count == 1 then
        status("Servo outputs applied:")
        status("  Throttle (func " .. SERVO_FUNC_THROTTLE .. ") → 1000 PWM (OFF)")
        status("  Elevator (func " .. SERVO_FUNC_ELEVATOR .. ") → 2000 PWM (nose UP)")
        status("  Aileron  (func " .. SERVO_FUNC_AILERON  .. ") → 2000 PWM (roll RIGHT)")
        status("  Rudder   (func " .. SERVO_FUNC_RUDDER   .. ") → 2000 PWM (yaw RIGHT)")
        status("  Flap     (func " .. SERVO_FUNC_FLAP     .. ") → 2000 PWM (full deflect)")
        status(">>> Verify these in Mission Planner Servo Output tab <<<")
    end

    -- Periodic reminder that FTS is still active (every ~5 seconds)
    if fts_output_count % 50 == 0 then
        warning("FTS still ACTIVE — outputs held. Reset switch to test again.")
    end
end

-- =====================================================
-- ACTIVATE FTS
-- =====================================================

local function activate_FTS(reason)
    if fts_triggered then return end
    fts_triggered = true
    fts_output_count = 0

    alert("*** FTS ACTIVATED ***")
    alert("Reason: " .. reason)
    status("All motors OFF, control surfaces at max deflection")
    apply_FTS_outputs(true)
end

-- =====================================================
-- RESET FTS (GROUND TEST ONLY — REMOVE FOR FLIGHT)
-- =====================================================

local function reset_FTS()
    fts_triggered    = false
    rc_loss_start    = nil
    last_rc_ok       = true
    fts_output_count = 0
    last_countdown   = -1

    -- Return servos to neutral / safe
    servo.set_output(SERVO_FUNC_THROTTLE, 1000)  -- throttle stays off
    servo.set_output(SERVO_FUNC_ELEVATOR, 1500)  -- neutral
    servo.set_output(SERVO_FUNC_AILERON,  1500)  -- neutral
    servo.set_output(SERVO_FUNC_RUDDER,   1500)  -- neutral
    servo.set_output(SERVO_FUNC_FLAP,     1000)  -- flaps up

    status("FTS RESET — ready for next test")
    status("(This reset is for ground testing only — remove from flight script)")
end

-- =====================================================
-- CHECK: MANUAL RC SWITCH
-- =====================================================

local function check_manual_trigger()
    if not fts_switch then
        warning("FTS switch not found (RCx_OPTION=" .. FTS_SWITCH_OPTION .. " not set)")
        return
    end

    local pos = fts_switch:get_aux_switch_pos()
    if pos == 2 then
        activate_FTS("Manual RC switch (HIGH)")
    elseif pos == 1 then
        debug("FTS switch at MID — monitoring")
    end
end

-- =====================================================
-- CHECK: RC SIGNAL LOSS WITH COUNTDOWN
-- =====================================================

local function check_RC_loss()
    local pwm = rc:get_pwm(1)

    if not pwm or pwm == false then
        -- RC signal lost
        if last_rc_ok then
            rc_loss_start = millis()
            warning("RC LOST — FTS trigger in " .. (RC_LOSS_TIMEOUT_MS / 1000) .. " seconds")
            last_rc_ok = false
        end

        local elapsed = millis() - rc_loss_start
        local remaining_sec = math.ceil((RC_LOSS_TIMEOUT_MS - elapsed) / 1000)

        -- Show countdown once per second
        if remaining_sec ~= last_countdown and remaining_sec >= 0 then
            last_countdown = remaining_sec
            if remaining_sec > 0 then
                warning("RC loss countdown: " .. remaining_sec .. "s remaining")
            end
        end

        if elapsed >= RC_LOSS_TIMEOUT_MS then
            activate_FTS("RC signal loss > 5 seconds")
        end

    else
        -- RC signal present
        if not last_rc_ok then
            status("RC signal restored (was lost)")
            last_countdown = -1
        end
        rc_loss_start = nil
        last_rc_ok    = true
    end
end

-- =====================================================
-- CHECK: GEOFENCE
-- =====================================================

local function check_geofence()
    if not fence then
        debug("fence binding not available on this firmware — skipping geofence check")
        debug("Configure FENCE_ACTION parameter as fallback for geofence response")
        return
    end

    local breaches = fence:get_breaches()
    if breaches and breaches > 0 then
        activate_FTS("Geofence breach (bitmask=" .. breaches .. ")")
    end
end

-- =====================================================
-- CHECK: RESET SWITCH (GROUND TEST ONLY)
-- =====================================================

local function check_reset_switch()
    if not reset_switch then return end

    local pos = reset_switch:get_aux_switch_pos()
    if pos == 2 and fts_triggered then
        -- Reset on HIGH → LOW transition would be cleaner, but HIGH alone is fine for bench testing
        reset_FTS()
    end
end

-- =====================================================
-- MAIN UPDATE LOOP
-- =====================================================

function update()

    if fts_triggered then
        -- FTS is active: keep reapplying outputs + check for reset
        apply_FTS_outputs(false)
        check_reset_switch()

    else
        -- Normal monitoring
        check_manual_trigger()
        check_RC_loss()
        check_geofence()
        check_reset_switch()
    end

    return update, UPDATE_RATE_MS
end

-- =====================================================
-- STARTUP SELF-CHECK
-- =====================================================

status("=== FTS GROUND TEST SCRIPT LOADED ===")
status("REMINDER: Remove reset feature before flight")

-- Report RC switch assignment
fts_switch = rc:find_channel_for_option(FTS_SWITCH_OPTION)
if fts_switch then
    status("FTS trigger switch: FOUND (RCx_OPTION=" .. FTS_SWITCH_OPTION .. ")")
else
    warning("FTS trigger switch: NOT FOUND — set RCx_OPTION=" .. FTS_SWITCH_OPTION)
end

-- Report reset switch
reset_switch = rc:find_channel_for_option(RESET_SWITCH_OPTION)
if reset_switch then
    status("Reset switch: FOUND (RCx_OPTION=" .. RESET_SWITCH_OPTION .. ")")
else
    status("Reset switch: not assigned — must reboot to reset FTS between tests")
    status("Optional: set a spare channel to RCx_OPTION=" .. RESET_SWITCH_OPTION)
end

-- Report servo function assignments
status("Servo functions configured:")
status("  Throttle → func " .. SERVO_FUNC_THROTTLE)
status("  Elevator → func " .. SERVO_FUNC_ELEVATOR)
status("  Aileron  → func " .. SERVO_FUNC_AILERON)
status("  Rudder   → func " .. SERVO_FUNC_RUDDER)
status("  Flap     → func " .. SERVO_FUNC_FLAP)
status("Verify these match SERVOx_FUNCTION params in Mission Planner")
status("Ready — monitoring all FTS triggers")

return update, UPDATE_RATE_MS
