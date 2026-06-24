-- =============================================================
-- FTS for ArduPlane
--
-- RC7_OPTION = 301
--
-- LOW    = AUTO: RC loss/geofence can trigger FTS
-- MIDDLE = FORCE FTS OFF / CLEAR
-- HIGH   = FORCE FTS ON
-- =============================================================

local AILERON_CH  = 0
local ELEVATOR_CH = 1
local THROTTLE_CH = 2
local RUDDER_CH   = 3
local FLAP_CH     = 4
local PUMP_CH     = 7

local FTS_SWITCH_OPTION = 301
local fts_switch = rc:find_channel_for_option(FTS_SWITCH_OPTION)

local UPDATE_RATE_MS = 100
local OVERRIDE_TIME_MS = 300

local THROTTLE_OFF_PWM  = 1000
local ELEVATOR_UP_PWM   = 1025
local AILERON_RIGHT_PWM = 1900
local RUDDER_RIGHT_PWM  = 1900
local FLAP_FULL_PWM     = 1900
local PUMP_OFF_PWM      = 1500

local STARTUP_GRACE_MS = 8000
local RC_LOSS_TIME_MS  = 5000

local script_start_ms = 0
local rc_seen_once = false
local rc_loss_start = nil

local manual_fts_active = false
local rc_loss_fts_active = false
local geofence_fts_active = false
local switch_force_off = false
local fts_triggered = false
local fts_reason = ""

local last_fts_state = false
local last_switch_pos = -1

local function now_ms()
    local ok, result = pcall(function()
        return millis():tofloat()
    end)

    if ok and type(result) == "number" then
        return result
    end

    return 0
end

local function apply_FTS_outputs()
    SRV_Channels:set_output_pwm_chan_timeout(THROTTLE_CH, THROTTLE_OFF_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(ELEVATOR_CH, ELEVATOR_UP_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(AILERON_CH, AILERON_RIGHT_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(RUDDER_CH, RUDDER_RIGHT_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(FLAP_CH, FLAP_FULL_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(PUMP_CH, PUMP_OFF_PWM, OVERRIDE_TIME_MS)
end

local function activate_FTS(reason)
    if not fts_triggered then
        fts_triggered = true
        fts_reason = reason
        gcs:send_text(0, "FTS ACTIVATED: " .. reason)
    end
end

local function clear_FTS()
    manual_fts_active = false
    rc_loss_fts_active = false
    geofence_fts_active = false
    fts_triggered = false
    fts_reason = ""
    rc_loss_start = nil
end

local function check_manual_switch()
    if not fts_switch then
        gcs:send_text(3, "FTS ERROR: RC7_OPTION not set to 301")
        return
    end

    local pos = fts_switch:get_aux_switch_pos()

    if pos ~= last_switch_pos then
        last_switch_pos = pos

        if pos == 0 then
            gcs:send_text(6, "FTS RC7 LOW: AUTO")
        elseif pos == 1 then
            gcs:send_text(4, "FTS RC7 MID: FORCE OFF / CLEAR")
        elseif pos == 2 then
            gcs:send_text(0, "FTS RC7 HIGH: FORCE ON")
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
        activate_FTS("Manual RC7 HIGH")
    end
end

local function rc_input_is_valid()
    local ok, result = pcall(function()
        return rc:has_valid_input()
    end)

    if not ok then
        gcs:send_text(2, "FTS WARNING: rc:has_valid_input() failed")
        return true
    end

    return result == true
end

local function check_RC_loss()
    if switch_force_off then return end

    local tnow = now_ms()
    if tnow == 0 then return end

    if tnow - script_start_ms < STARTUP_GRACE_MS then
        return
    end

    local rc_valid = rc_input_is_valid()

    if rc_valid then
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
        rc_loss_fts_active = true
        activate_FTS("RC loss >5s")
    end
end

local function check_geofence()
    if switch_force_off then return end

    local ok, breaches = pcall(function()
        return fence:get_breaches()
    end)

    if ok and breaches and breaches > 0 then
        geofence_fts_active = true
        activate_FTS("Geofence breach")
    else
        geofence_fts_active = false
    end
end

function update()
    check_manual_switch()

    if not fts_triggered then
        check_RC_loss()
        check_geofence()
    else
        apply_FTS_outputs()
    end

    if fts_triggered ~= last_fts_state then
        last_fts_state = fts_triggered

        if not fts_triggered then
            gcs:send_text(2, "FTS CLEARED/OFF")
        end
    end

    return update, UPDATE_RATE_MS
end

script_start_ms = now_ms()

gcs:send_text(5, "FTS Loaded: LOW=AUTO, MID=CLEAR/OFF, HIGH=ON")
gcs:send_text(5, "RC loss uses rc:has_valid_input(), 5s delay")

return update, UPDATE_RATE_MS