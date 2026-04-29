-- =============================================================
-- Flight Termination System (FTS) for ArduPlane
-- Triggers:
--   1. Manual RC switch    (RCx_OPTION = 300, i.e. Scripting1)
--   2. RC signal loss for 5 continuous seconds
--   3. Geofence breach
--
-- SERVOx_FUNCTION numbers used (set in Mission Planner):
--   Throttle  = 70   (Primary throttle, fixed-wing)
--   Elevator  = 19   (Pitch control)
--   Aileron   = 4    (Roll control)
--   Rudder    = 21   (Yaw control)
--   Flap      = 3    (Flap/spoiler surfaces)
--
-- Source: https://ardupilot.org/plane/docs/common-rcoutput-mapping.html
-- Source: https://ardupilot.org/plane/docs/common-lua-scripts.html
-- =============================================================

-- Servo function numbers from SERVOx_FUNCTION parameter list
-- Source: ardupilot.org/plane/docs/common-rcoutput-mapping.html
local SERVO_FUNC_THROTTLE = 70
local SERVO_FUNC_ELEVATOR = 19
local SERVO_FUNC_AILERON  = 4
local SERVO_FUNC_RUDDER   = 21
local SERVO_FUNC_FLAP     = 3

-- RC scripting channel: set one of your RCx_OPTION = 300 (Scripting1)
-- rc:find_channel_for_option() is documented in the ArduPilot Lua API
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html (RC Channels section)
local fts_switch = rc:find_channel_for_option(300)

-- Timer for RC loss detection (holds millis() timestamp or nil)
local rc_loss_start = nil

-- One-shot flag: once FTS fires, it stays active permanently
local fts_triggered = false

-- =============================================================
-- FUNCTION: apply_FTS_outputs
-- Called every loop cycle after FTS is triggered.
-- Continuously overrides servo outputs so the flight controller
-- cannot resume normal control between cycles.
--
-- servo.set_output(function_num, pwm) sets all outputs assigned
-- to that SERVOx_FUNCTION number. PWM 1000 = min, 2000 = max.
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
--         (Servo Channels section: "servo.set_output")
-- =============================================================
local function apply_FTS_outputs()
    -- Kill throttle/motor: set to minimum PWM (1000)
    servo.set_output(SERVO_FUNC_THROTTLE, 1000)

    -- Pitch: full nose up → elevator to maximum (2000)
    servo.set_output(SERVO_FUNC_ELEVATOR, 2000)

    -- Roll: full right → aileron to maximum (2000)
    servo.set_output(SERVO_FUNC_AILERON, 2000)

    -- Yaw: full right → rudder to maximum (2000)
    servo.set_output(SERVO_FUNC_RUDDER, 2000)

    -- Movable surfaces (flaps/spoilers): full deflection (2000)
    servo.set_output(SERVO_FUNC_FLAP, 2000)
end

-- =============================================================
-- FUNCTION: activate_FTS
-- Sets the flag and sends a GCS alert message.
-- gcs:send_text(severity, message) — severity 0 = EMERGENCY
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
--         (GCS section)
-- =============================================================
local function activate_FTS(reason)
    if fts_triggered then
        return
    end
    fts_triggered = true
    gcs:send_text(0, "FTS ACTIVATED: " .. reason)
end

-- =============================================================
-- FUNCTION: check_manual_trigger
-- Reads the RC switch assigned to RCx_OPTION = 300 (Scripting1).
-- get_aux_switch_pos() returns:
--   0 = LOW, 1 = MIDDLE, 2 = HIGH
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
--         (RC Channels section: rc:find_channel_for_option)
-- =============================================================
local function check_manual_trigger()
    if not fts_switch then
        -- No channel assigned to RCx_OPTION 300; skip silently
        return
    end
    local pos = fts_switch:get_aux_switch_pos()
    if pos == 2 then
        -- Switch flipped to HIGH position by pilot
        activate_FTS("Manual switch")
    end
end

-- =============================================================
-- FUNCTION: check_RC_loss
-- Monitors RC channel 1 PWM. rc:get_pwm(channel) returns the
-- PWM value (indexed from 1), or FALSE (not nil) if unavailable.
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
--         (RC Channels section: "get_pwm() - Returns false if
--          channel is not available")
-- =============================================================
local function check_RC_loss()
    local pwm = rc:get_pwm(1)

    -- rc:get_pwm returns false (not nil) when RC is lost
    if not pwm or pwm == false then
        if rc_loss_start == nil then
            rc_loss_start = millis()
        end
        -- millis() returns uint32_t; arithmetic works correctly
        if (millis() - rc_loss_start) > 5000 then
            activate_FTS("RC loss >5s")
        end
    else
        -- RC signal restored: reset timer
        rc_loss_start = nil
    end
end

-- =============================================================
-- FUNCTION: check_geofence
-- Checks if the vehicle has breached any geofence.
-- fence:get_breaches() returns an integer bitmask of breached
-- fence types (>0 means at least one fence is breached).
-- NOTE: If your firmware does not expose fence:get_breaches(),
-- this will error. In that case, remove or comment this block
-- and rely on the built-in FENCE_ACTION parameter instead.
-- Source: ArduPilot Lua docs.lua binding for fence object
-- =============================================================
local function check_geofence()
    local breaches = fence:get_breaches()
    -- Returns nil if fence system not available, or integer bitmask
    if breaches and breaches > 0 then
        activate_FTS("Geofence breach")
    end
end

-- =============================================================
-- MAIN UPDATE LOOP
-- Runs every 100ms (10 Hz). Checks all three triggers.
-- If FTS is active, KEEPS applying outputs every cycle so the
-- autopilot cannot override them between scheduler runs.
-- Returning (update, 100) reschedules this function.
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
--         (Sample Script section)
-- =============================================================
function update()
    if not fts_triggered then
        check_manual_trigger()
        check_RC_loss()
        check_geofence()
    else
        -- FTS is active: reapply every cycle to prevent autopilot override
        apply_FTS_outputs()
    end

    return update, 100
end

-- Schedule first call 100ms after script loads
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
return update, 100