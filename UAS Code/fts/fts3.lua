-- =============================================================
-- Flight Termination System (FTS) for ArduPlane
--
-- RC7_OPTION = 301
--
-- LOW    = AUTO: RC loss/geofence can trigger FTS
-- MIDDLE = FORCE FTS OFF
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
local ELEVATOR_UP_PWM   = 1975
local AILERON_RIGHT_PWM = 1900
local RUDDER_RIGHT_PWM  = 1900
local FLAP_FULL_PWM     = 1900
local PUMP_OFF_PWM      = 1500

local rc_loss_start = nil

local manual_fts_active = false
local rc_loss_fts_active = false
local geofence_fts_active = false
local switch_force_off = false
local fts_triggered = false

local last_fts_state = false
local last_switch_pos = -1

local function apply_FTS_outputs()
    SRV_Channels:set_output_pwm_chan_timeout(THROTTLE_CH, THROTTLE_OFF_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(ELEVATOR_CH, ELEVATOR_UP_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(AILERON_CH, AILERON_RIGHT_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(RUDDER_CH, RUDDER_RIGHT_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(FLAP_CH, FLAP_FULL_PWM, OVERRIDE_TIME_MS)
    SRV_Channels:set_output_pwm_chan_timeout(PUMP_CH, PUMP_OFF_PWM, OVERRIDE_TIME_MS)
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
            gcs:send_text(6, "FTS RC7 LOW: AUTO MODE")
        elseif pos == 1 then
            gcs:send_text(6, "FTS RC7 MID: FORCE OFF")
        elseif pos == 2 then
            gcs:send_text(0, "FTS RC7 HIGH: FORCE ON")
        end
    end

    if pos == 0 then
        manual_fts_active = false
        switch_force_off = false

    elseif pos == 1 then
        manual_fts_active = false
        switch_force_off = true

    elseif pos == 2 then
        manual_fts_active = true
        switch_force_off = false
    end
end

local function check_RC_loss()
    local pwm = rc:get_pwm(1)

    if not pwm or pwm == false then
        if rc_loss_start == nil then
            rc_loss_start = millis()
        end

        if (millis() - rc_loss_start) > 5000 then
            rc_loss_fts_active = true
        end
    else
        rc_loss_start = nil
        rc_loss_fts_active = false
    end
end

local function check_geofence()
    local breaches = fence:get_breaches()

    if breaches and breaches > 0 then
        geofence_fts_active = true
    else
        geofence_fts_active = false
    end
end

local function update_FTS_state()
    if switch_force_off then
        fts_triggered = false
    else
        fts_triggered =
            manual_fts_active or
            rc_loss_fts_active or
            geofence_fts_active
    end

    if fts_triggered ~= last_fts_state then
        last_fts_state = fts_triggered

        if fts_triggered then
            if manual_fts_active then
                gcs:send_text(0, "FTS ACTIVATED: RC7 HIGH force ON")
            elseif rc_loss_fts_active then
                gcs:send_text(0, "FTS ACTIVATED: RC loss >5s")
            elseif geofence_fts_active then
                gcs:send_text(0, "FTS ACTIVATED: Geofence breach")
            else
                gcs:send_text(0, "FTS ACTIVATED")
            end
        else
            gcs:send_text(2, "FTS CLEARED/OFF")
        end
    end
end

function update()
    check_manual_switch()
    check_RC_loss()
    check_geofence()
    update_FTS_state()

    if fts_triggered then
        apply_FTS_outputs()
    end

    return update, UPDATE_RATE_MS
end

gcs:send_text(5, "FTS Loaded: LOW=AUTO, MID=OFF, HIGH=ON")

return update, UPDATE_RATE_MS