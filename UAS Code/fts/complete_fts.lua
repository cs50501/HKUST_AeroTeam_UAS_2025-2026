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
-- AUTO-CLEAR BEHAVIOUR:
--   Geofence breach FTS clears when aircraft is back inside fence
--   RC-loss FTS clears when RC signal is regained
-- =============================================================

gcs:send_text(0, "FTS: script loaded")

-- =============================================================
-- CHANNEL INDICES, 0-based physical servo output numbers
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

local FTS_SWITCH_OPTION = 301

-- =============================================================
-- TIMING
-- =============================================================

local UPDATE_RATE_MS   = 100
local OVERRIDE_TIME_MS = 300

-- =============================================================
-- FTS OUTPUT PWM VALUES
-- Verify directions physically before flying
-- =============================================================

local THROTTLE_OFF_PWM  = 1000
local ELEVATOR_UP_PWM   = 1025
local AILERON_RIGHT_PWM = 1900
local RUDDER_RIGHT_PWM  = 1900
local FLAP_FULL_PWM     = 1900
local PUMP_OFF_PWM      = 1500

-- =============================================================
-- RC LOSS DETECTION
-- =============================================================

local STARTUP_GRACE_MS = 8000
local RC_LOSS_TIME_MS  = 5000

-- =============================================================
-- STATE
-- =============================================================

local fts_switch = nil
local script_start_ms = 0

local rc_seen_once = false
local rc_loss_start = nil

local manual_fts_active   = false
local rc_loss_fts_active  = false
local geofence_fts_active = false

local fts_triggered = false
local fts_reason = ""

local switch_force_off = false
local last_switch_pos = -1
local last_fts_state = false

local geofence_warned_unavailable = false
local geofence_binding_confirmed = false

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

    local t = millis()
    if type(t) == "number" then
        return t
    end

    return 0
end

-- =============================================================
-- FTS OUTPUT
-- =============================================================

local function apply_FTS_outputs()
    SRV_Channels:set_output_pwm_chan_timeout(THROTTLE_CH,  THROTTLE_OFF_PWM,  OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(ELEVATOR_CH,  ELEVATOR_UP_PWM,   OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(AILERON_CH,   AILERON_RIGHT_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(RUDDER_CH,    RUDDER_RIGHT_PWM,  OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(FLAP_CH,      FLAP_FULL_PWM,     OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(PUMP_CH,      PUMP_OFF_PWM,      OVERRIDE_TIME_MS)
end

-- =============================================================
-- FTS STATE LOGIC
-- =============================================================

local function recompute_FTS_state()
    if switch_force_off then
        fts_triggered = false
        fts_reason = ""
        return
    end

    if manual_fts_active then
        fts_triggered = true
        fts_reason = "Manual switch HIGH"

    elseif rc_loss_fts_active then
        fts_triggered = true
        fts_reason = "RC loss"

    elseif geofence_fts_active then
        fts_triggered = true
        fts_reason = "Geofence breach"

    else
        fts_triggered = false
        fts_reason = ""
    end
end

local function clear_FTS()
    manual_fts_active   = false
    rc_loss_fts_active  = false
    geofence_fts_active = false

    fts_triggered = false
    fts_reason = ""

    rc_loss_start = nil

    gcs:send_text(5, "FTS: cleared by MID switch")
end

-- =============================================================
-- MANUAL SWITCH CHECK
-- =============================================================

local function check_manual_switch()
    if not fts_switch then
        gcs:send_text(3, "FTS ERROR: no channel found for RCx_OPTION=" ..
            tostring(FTS_SWITCH_OPTION))
        return
    end

    local pos = fts_switch:get_aux_switch_pos()

    if pos ~= last_switch_pos then
        last_switch_pos = pos

        if pos == 0 then
            gcs:send_text(5, "FTS switch LOW: AUTO mode")
        elseif pos == 1 then
            gcs:send_text(4, "FTS switch MID: FORCE OFF / CLEAR")
        elseif pos == 2 then
            gcs:send_text(0, "FTS switch HIGH: FORCE ON")
        end
    end

    if pos == 0 then
        manual_fts_active = false
        switch_force_off = false

    elseif pos == 1 then
        switch_force_off = true
        clear_FTS()

    elseif pos == 2 then
        manual_fts_active = true
        switch_force_off = false
    end
end

-- =============================================================
-- RC LOSS CHECK
-- Clears automatically when RC signal is regained
-- =============================================================

local function check_RC_loss()
    if switch_force_off then
        return
    end

    local tnow = now_ms()
    if tnow == 0 then
        return
    end

    if tnow - script_start_ms < STARTUP_GRACE_MS then
        return
    end

    local ok, rc_valid = pcall(function()
        return rc:has_valid_input()
    end)

    if not ok then
        gcs:send_text(2, "FTS WARNING: rc:has_valid_input() failed")
        return
    end

    if rc_valid then
        if not rc_seen_once then
            gcs:send_text(5, "FTS: RC signal first detected")
        end

        if rc_loss_fts_active then
            gcs:send_text(5, "FTS: RC signal regained — RC-loss FTS cleared")
        end

        rc_seen_once = true
        rc_loss_start = nil
        rc_loss_fts_active = false
        return
    end

    if not rc_seen_once then
        return
    end

    if rc_loss_start == nil then
        rc_loss_start = tnow
        gcs:send_text(4, "FTS: RC loss timer started")
        return
    end

    if tnow - rc_loss_start >= RC_LOSS_TIME_MS then
        if not rc_loss_fts_active then
            gcs:send_text(0, "FTS ACTIVATED: RC loss >5s")
        end

        rc_loss_fts_active = true
    end
end

-- =============================================================
-- GEOFENCE CHECK
-- Clears automatically when aircraft is back inside fence
-- =============================================================

local function safe_breach_to_number(breaches)
    if type(breaches) == "number" then
        return breaches
    end

    local ok1, val1 = pcall(function()
        return breaches:tofloat()
    end)

    if ok1 and type(val1) == "number" then
        return val1
    end

    local ok2, val2 = pcall(function()
        return breaches:toint()
    end)

    if ok2 and type(val2) == "number" then
        return val2
    end

    local n = tonumber(tostring(breaches))
    if n then
        return n
    end

    return 0
end

local function check_geofence()
    if switch_force_off then
        return
    end

    if not fence then
        if not geofence_warned_unavailable then
            gcs:send_text(2, "FTS: fence binding NOT available")
            geofence_warned_unavailable = true
        end
        return
    end

    if not geofence_binding_confirmed then
        gcs:send_text(5, "FTS: fence binding confirmed")
        geofence_binding_confirmed = true
    end

    local ok, breaches = pcall(function()
        return fence:get_breaches()
    end)

    if not ok then
        if not geofence_warned_unavailable then
            gcs:send_text(2, "FTS: fence:get_breaches() error")
            geofence_warned_unavailable = true
        end
        return
    end

    local breach_value = 0

    if breaches ~= nil then
        breach_value = safe_breach_to_number(breaches)
    end

    if breach_value > 0 then
        if not geofence_fts_active then
            gcs:send_text(0, "FTS ACTIVATED: Geofence breach")
        end

        geofence_fts_active = true

    else
        if geofence_fts_active then
            gcs:send_text(5, "FTS: geofence clear — aircraft back inside fence")
        end

        geofence_fts_active = false
    end
end

-- =============================================================
-- MAIN LOOP
-- =============================================================

function update()
    check_manual_switch()

    check_RC_loss()
    check_geofence()

    recompute_FTS_state()

    if fts_triggered then
        apply_FTS_outputs()
    end

    if fts_triggered ~= last_fts_state then
        last_fts_state = fts_triggered

        if fts_triggered then
            gcs:send_text(0, "FTS ACTIVE: " .. fts_reason)
        else
            gcs:send_text(4, "FTS OFF/CLEARED")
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
        tostring(FTS_SWITCH_OPTION))
end

gcs:send_text(5, "FTS: LOW=AUTO, MID=CLEAR/OFF, HIGH=ON")
gcs:send_text(5, "FTS: RC loss auto-clears when signal returns")
gcs:send_text(5, "FTS: geofence auto-clears when back inside fence")

return update, UPDATE_RATE_MS