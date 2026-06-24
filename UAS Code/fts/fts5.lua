-- =============================================================
-- FTS for ArduPlane
-- UAS Challenge 2026
-- =============================================================
--
-- RC7_OPTION = 301
--
-- SWITCH POSITIONS:
--   LOW    = AUTO mode: RC loss and geofence can trigger FTS
--   MIDDLE = FORCE FTS OFF / CLEAR all triggers
--   HIGH   = FORCE FTS ON immediately
--
-- FTS TRIGGERS:
--   1. Manual switch HIGH
--   2. RC signal loss for 5 seconds (after grace period)
--   3. Geofence breach (if fence binding available on firmware)
--
-- GEOFENCE NOTES:
--   Requires in Mission Planner:
--     FENCE_ENABLE = 1
--     FENCE_TYPE   = 4 (polygon) or 2 (circle) or 6 (both)
--     FENCE_ACTION = 0 (let Lua handle it, not ArduPlane RTL)
--   If fence binding is not available on your firmware, the script
--   will warn you and you must use FENCE_ACTION as a backup.
--
-- SERVO CHANNEL INDICES (0-based physical channel numbers):
--   AILERON  = 0  (SERVO1)
--   ELEVATOR = 1  (SERVO2)
--   THROTTLE = 2  (SERVO3)
--   RUDDER   = 3  (SERVO4)
--   FLAP     = 4  (SERVO5)
--   PUMP     = 7  (SERVO8)
--
-- =============================================================

gcs:send_text(0, "FTS: script loaded")

-- =============================================================
-- CHANNEL INDICES (0-based physical channel numbers)
-- These are the actual servo output pin indices, NOT function numbers.
-- Verify these match your physical wiring in Mission Planner
-- Servo Output tab before flying.
-- =============================================================

local AILERON_CH  = 0   -- SERVO1
local ELEVATOR_CH = 1   -- SERVO2
local THROTTLE_CH = 2   -- SERVO3
local RUDDER_CH   = 3   -- SERVO4
local FLAP_CH     = 4   -- SERVO5
local PUMP_CH     = 7   -- SERVO8

-- =============================================================
-- SWITCH CONFIGURATION
-- =============================================================

-- RC channel option for FTS switch.
-- Set RCx_OPTION = 301 on your chosen switch channel.
local FTS_SWITCH_OPTION = 301

-- =============================================================
-- TIMING
-- =============================================================

local UPDATE_RATE_MS  = 100   -- main loop rate (10 Hz)
local OVERRIDE_TIME_MS = 300  -- servo override timeout — must be > UPDATE_RATE_MS

-- =============================================================
-- FTS OUTPUT PWM VALUES
-- Verify physical surface direction during ground test before flying.
-- If a surface moves the wrong way, swap its value between 1000/2000.
-- =============================================================

local THROTTLE_OFF_PWM  = 1000   -- motor off
local ELEVATOR_UP_PWM   = 1025   -- full nose up (verify direction physically)
local AILERON_RIGHT_PWM = 1900   -- full right roll (verify direction physically)
local RUDDER_RIGHT_PWM  = 1900   -- full right yaw (verify direction physically)
local FLAP_FULL_PWM     = 1900   -- full flap deflection
local PUMP_OFF_PWM      = 1500   -- pump stopped (servo-type ESC: 1500 = neutral)

-- =============================================================
-- RC LOSS DETECTION
-- =============================================================

-- Time after boot to ignore RC loss (allows receiver to initialise).
local STARTUP_GRACE_MS = 8000

-- RC must be missing for this long before FTS triggers.
local RC_LOSS_TIME_MS = 5000

-- =============================================================
-- STATE
-- =============================================================

local fts_switch     = nil
local script_start_ms = 0

-- RC loss tracking
local rc_seen_once   = false
local rc_loss_start  = nil

-- Trigger flags
local manual_fts_active   = false
local rc_loss_fts_active  = false
local geofence_fts_active = false

-- Combined trigger state
local fts_triggered  = false
local fts_reason     = ""

-- Switch state tracking
local switch_force_off = false
local last_switch_pos  = -1
local last_fts_state   = false

-- Geofence diagnostic flags — logged once only, not every cycle
local geofence_warned_unavailable = false
local geofence_binding_confirmed  = false

-- =============================================================
-- TIME HELPER
-- =============================================================

local function now_ms()
    local ok, result = pcall(function()
        return millis():tofloat()
    end)

    if ok and type(result) == "number" then
        return result
    end

    -- Fallback for firmware where millis() returns plain number
    local t = millis()
    if type(t) == "number" then return t end

    return 0
end

-- =============================================================
-- FTS OUTPUT
-- =============================================================

-- Applies all FTS servo outputs with a timeout.
-- Called every update cycle while FTS is active so autopilot
-- cannot override between cycles.
local function apply_FTS_outputs()
    SRV_Channels:set_output_pwm_chan_timeout(THROTTLE_CH,  THROTTLE_OFF_PWM,  OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(ELEVATOR_CH,  ELEVATOR_UP_PWM,   OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(AILERON_CH,   AILERON_RIGHT_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(RUDDER_CH,    RUDDER_RIGHT_PWM,  OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(FLAP_CH,      FLAP_FULL_PWM,     OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(PUMP_CH,      PUMP_OFF_PWM,      OVERRIDE_TIME_MS)
end

-- =============================================================
-- FTS ACTIVATION AND CLEARING
-- =============================================================

local function activate_FTS(reason)
    if not fts_triggered then
        fts_triggered = true
        fts_reason    = reason
        gcs:send_text(0, "FTS ACTIVATED: " .. reason)
        gcs:send_text(0, "FTS: all motors off, surfaces to FTS position")
    end
end

local function clear_FTS()
    manual_fts_active   = false
    rc_loss_fts_active  = false
    geofence_fts_active = false
    fts_triggered       = false
    fts_reason          = ""
    rc_loss_start       = nil
    gcs:send_text(5, "FTS: cleared by MID switch")
end

-- =============================================================
-- MANUAL SWITCH CHECK
--
-- LOW    = AUTO: automatic triggers enabled, manual FTS off
-- MIDDLE = force FTS off and clear all triggers
-- HIGH   = force FTS on immediately
-- =============================================================

local function check_manual_switch()
    if not fts_switch then
        gcs:send_text(3, "FTS ERROR: no channel found for RCx_OPTION=" ..
            tostring(FTS_SWITCH_OPTION))
        return
    end

    local pos = fts_switch:get_aux_switch_pos()

    -- Log only on transition, not every cycle
    if pos ~= last_switch_pos then
        last_switch_pos = pos

        if pos == 0 then
            gcs:send_text(5, "FTS switch LOW: AUTO mode — RC loss and geofence active")
        elseif pos == 1 then
            gcs:send_text(4, "FTS switch MID: FORCE OFF — clearing all triggers")
        elseif pos == 2 then
            gcs:send_text(0, "FTS switch HIGH: FORCE ON")
        end
    end

    if pos == 0 then
        -- AUTO: manual trigger off, automatic triggers allowed
        manual_fts_active = false
        switch_force_off  = false

    elseif pos == 1 then
        -- Force off: clear everything
        switch_force_off = true
        clear_FTS()

    elseif pos == 2 then
        -- Force on: manual trigger
        manual_fts_active = true
        switch_force_off  = false
        activate_FTS("Manual switch HIGH")
    end
end

-- =============================================================
-- RC LOSS CHECK
--
-- Uses rc:has_valid_input() — works regardless of whether receiver
-- holds last PWM or drops to zero on signal loss.
-- Only triggers after:
--   1. Startup grace period has expired
--   2. RC has been seen at least once (rc_seen_once = true)
--   3. Signal then disappears for RC_LOSS_TIME_MS continuously
-- =============================================================

local function check_RC_loss()
    if switch_force_off then return end

    local tnow = now_ms()
    if tnow == 0 then return end

    -- Ignore RC loss during startup grace period
    if tnow - script_start_ms < STARTUP_GRACE_MS then
        return
    end

    -- Check if RC input is valid using the official ArduPilot Lua binding
    local ok, rc_valid = pcall(function()
        return rc:has_valid_input()
    end)

    if not ok then
        -- has_valid_input() not available on this firmware
        gcs:send_text(2, "FTS WARNING: rc:has_valid_input() failed: " .. tostring(rc_valid))
        gcs:send_text(2, "FTS: RC loss detection unavailable on this firmware build")
        return
    end

    if rc_valid then
        -- RC signal present and valid
        if not rc_seen_once then
            gcs:send_text(5, "FTS: RC signal first detected — RC loss detection now active")
        end
        rc_seen_once  = true
        rc_loss_start = nil
        rc_loss_fts_active = false
        return
    end

    -- RC signal is invalid/missing
    if not rc_seen_once then
        -- Never seen RC since boot — do not trigger yet
        return
    end

    -- Start loss timer on first missing cycle
    if rc_loss_start == nil then
        rc_loss_start = tnow
        gcs:send_text(4, "FTS: RC loss detected — " ..
            tostring(RC_LOSS_TIME_MS / 1000) .. "s timer started")
        return
    end

    local elapsed = tnow - rc_loss_start

    -- Show countdown once per second
    local remaining_s = math.ceil((RC_LOSS_TIME_MS - elapsed) / 1000)
    if remaining_s > 0 and remaining_s ~= math.ceil((RC_LOSS_TIME_MS - (elapsed - UPDATE_RATE_MS)) / 1000) then
        gcs:send_text(4, "FTS: RC loss countdown " .. tostring(remaining_s) .. "s")
    end

    -- Trigger after timeout
    if elapsed >= RC_LOSS_TIME_MS then
        rc_loss_fts_active = true
        activate_FTS("RC loss >" .. tostring(RC_LOSS_TIME_MS / 1000) .. "s")
    end
end

-- =============================================================
-- GEOFENCE CHECK
--
-- Checks fence:get_breaches() for any active breach.
-- Handles three known issues:
--   1. fence binding being nil (not exposed by this firmware)
--   2. get_breaches() throwing a Lua error
--   3. get_breaches() returning a userdata type instead of a number
--
-- If fence binding is unavailable, a one-time warning is logged
-- and you should configure FENCE_ACTION in ArduPlane parameters
-- as a backup geofence response.
-- =============================================================

local function safe_breach_to_number(breaches)
    -- Already a plain number
    if type(breaches) == "number" then
        return breaches
    end

    -- Try userdata float conversion
    local ok1, val1 = pcall(function() return breaches:tofloat() end)
    if ok1 and type(val1) == "number" then
        return val1
    end

    -- Try userdata int conversion
    local ok2, val2 = pcall(function() return breaches:toint() end)
    if ok2 and type(val2) == "number" then
        return val2
    end

    -- Last resort: convert via string
    local n = tonumber(tostring(breaches))
    if n then return n end

    return 0
end

local function check_geofence()
    if switch_force_off then return end

    -- Step 1: confirm fence binding exists on this firmware
    if not fence then
        if not geofence_warned_unavailable then
            gcs:send_text(2, "FTS: fence binding NOT available on this firmware")
            gcs:send_text(2, "FTS: set FENCE_ACTION=4 in params as backup")
            gcs:send_text(2, "FTS: geofence trigger DISABLED in Lua script")
            geofence_warned_unavailable = true
        end
        return
    end

    -- Step 2: confirm fence is enabled
    if not geofence_binding_confirmed then
        gcs:send_text(5, "FTS: fence binding confirmed available")
        gcs:send_text(5, "FTS: verify FENCE_ENABLE=1 and FENCE_TYPE set in params")
        geofence_binding_confirmed = true
    end

    -- Step 3: call get_breaches() safely
    local ok, breaches = pcall(function()
        return fence:get_breaches()
    end)

    if not ok then
        -- get_breaches() threw an error — log once and stop checking
        if not geofence_warned_unavailable then
            gcs:send_text(2, "FTS: fence:get_breaches() error: " .. tostring(breaches))
            gcs:send_text(2, "FTS: set FENCE_ACTION=4 in params as backup")
            geofence_warned_unavailable = true
        end
        return
    end

    -- Step 4: nil check (fence present but returned nil)
    if breaches == nil then
        geofence_fts_active = false
        return
    end

    -- Step 5: type-safe conversion and comparison
    local breach_value = safe_breach_to_number(breaches)

    if breach_value > 0 then
        geofence_fts_active = true
        activate_FTS("Geofence breach (bitmask=" .. tostring(breach_value) .. ")")
    else
        geofence_fts_active = false
    end
end

-- =============================================================
-- MAIN LOOP
-- =============================================================

function update()
    -- Always check the manual switch first
    check_manual_switch()

    if fts_triggered then
        -- FTS is active: continuously reapply outputs every cycle
        -- so autopilot cannot override between scheduler calls
        apply_FTS_outputs()
    else
        -- Not triggered: check automatic triggers
        check_RC_loss()
        check_geofence()
    end

    -- Log state transitions
    if fts_triggered ~= last_fts_state then
        last_fts_state = fts_triggered
        if not fts_triggered then
            gcs:send_text(4, "FTS: state changed to OFF/CLEARED")
        end
    end

    return update, UPDATE_RATE_MS
end

-- =============================================================
-- STARTUP
-- =============================================================

script_start_ms = now_ms()

fts_switch = rc:find_channel_for_option(FTS_SWITCH_OPTION)

if fts_switch then
    gcs:send_text(5, "FTS: switch found on RCx_OPTION=" .. tostring(FTS_SWITCH_OPTION))
else
    gcs:send_text(1, "FTS ERROR: no channel set to RCx_OPTION=" ..
        tostring(FTS_SWITCH_OPTION) ..
        " — manual FTS switch will not work")
end

gcs:send_text(5, "FTS: LOW=AUTO, MID=CLEAR/OFF, HIGH=ON")
gcs:send_text(5, "FTS: RC loss uses rc:has_valid_input() with " ..
    tostring(RC_LOSS_TIME_MS / 1000) .. "s delay")
gcs:send_text(5, "FTS: startup grace period " ..
    tostring(STARTUP_GRACE_MS / 1000) .. "s")
gcs:send_text(5, "FTS: geofence check active — fence binding check on first cycle")

return update, UPDATE_RATE_MS