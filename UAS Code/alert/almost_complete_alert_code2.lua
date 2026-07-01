-- =============================================================
-- ALERT / RELAY CONTROL
-- UAS Challenge 2026
-- =============================================================
--
-- RC12_OPTION = 302
--
-- SWITCH POSITIONS:
--   LOW    = AUTO mode: alert triggered by landing-outside-runway
--            condition (condition logic TBD — placeholder below)
--   MIDDLE = FORCE alert OFF at all times
--   HIGH   = FORCE alert ON at all times
--
-- SERVO SETUP:
--   SERVO10_FUNCTION = 95  (or whichever output drives the relay)
-- =============================================================

gcs:send_text(5, "ALERT: script loaded")

-- =============================================================
-- CONFIGURATION
-- =============================================================

local ALERT_SWITCH_OPTION = 302       -- RCx_OPTION value for the alert switch
local RELAY_FUNCTION      = 95        -- SRV_Channels function number for relay

local RELAY_OFF_PWM       = 1500
local RELAY_ON_PWM        = 1100      -- Change to 2000 if relay polarity requires it

local UPDATE_RATE_MS      = 100

-- =============================================================
-- STATE
-- =============================================================

local alert_switch         = nil
local last_switch_pos      = -1

local manual_alert_active  = false    -- HIGH switch forces ON
local auto_alert_active    = false    -- AUTO condition triggers ON
local switch_force_off     = false    -- MID switch forces OFF

local alert_active         = false    -- resolved output state
local last_alert_state     = false

-- =============================================================
-- RELAY OUTPUT
-- =============================================================

local function set_relay(on)
    if on then
        SRV_Channels:set_output_pwm(RELAY_FUNCTION, RELAY_ON_PWM)
    else
        SRV_Channels:set_output_pwm(RELAY_FUNCTION, RELAY_OFF_PWM)
    end
end

-- =============================================================
-- RESOLVED ALERT STATE
-- =============================================================

local function recompute_alert_state()
    if switch_force_off then
        alert_active = false
        return
    end

    if manual_alert_active or auto_alert_active then
        alert_active = true
    else
        alert_active = false
    end
end

-- =============================================================
-- MANUAL SWITCH
-- =============================================================

local function check_manual_switch()
    if not alert_switch then
        gcs:send_text(3, "ALERT ERROR: no channel found for RCx_OPTION=" ..
            tostring(ALERT_SWITCH_OPTION))
        return
    end

    local pos = alert_switch:get_aux_switch_pos()
    -- 0 = LOW (AUTO), 1 = MID (force OFF), 2 = HIGH (force ON)

    if pos ~= last_switch_pos then
        last_switch_pos = pos

        if pos == 0 then
            gcs:send_text(5, "ALERT switch LOW: AUTO mode")
        elseif pos == 1 then
            gcs:send_text(5, "ALERT switch MID: FORCE OFF")
        elseif pos == 2 then
            gcs:send_text(0, "ALERT switch HIGH: FORCE ON")
        end
    end

    if pos == 0 then
        manual_alert_active = false
        switch_force_off    = false

    elseif pos == 1 then
        manual_alert_active = false
        auto_alert_active   = false
        switch_force_off    = true

    elseif pos == 2 then
        manual_alert_active = true
        switch_force_off    = false
    end
end

-- =============================================================
-- AUTO CONDITION: LANDED OUTSIDE RUNWAY
--
-- TODO: replace the placeholder below with the real runway
-- boundary / geofence check once the logic is confirmed.
--
-- Possible approaches:
--   1. A dedicated geofence zone covering the runway — alert fires
--      when the plane is on the ground AND outside that zone.
--   2. GPS coordinate bounding-box check on touchdown.
--   3. Any other condition your team decides on.
--
-- The placeholder always returns false (never auto-triggers)
-- so the switch alone drives the relay until the logic is added.
-- =============================================================

local function check_auto_condition()
    if switch_force_off then
        auto_alert_active = false
        return
    end

    -- *** PLACEHOLDER — replace with real runway-boundary logic ***
    local outside_runway = false

    -- Example skeleton (not active — remove the 'false and' guard when ready):
    --[[
    local ok, breaches = pcall(function()
        return fence:get_breaches()
    end)
    if ok and breaches ~= nil then
        local val = tonumber(tostring(breaches)) or 0
        -- Only care about a breach while on the ground / low altitude
        local airspeed_ok, spd = pcall(function() return ahrs:get_velocity_NED() end)
        outside_runway = (val > 0)   -- refine with altitude / ground-speed gate
    end
    --]]

    if outside_runway then
        if not auto_alert_active then
            gcs:send_text(0, "ALERT ACTIVATED: landed outside runway")
        end
        auto_alert_active = true
    else
        if auto_alert_active then
            gcs:send_text(5, "ALERT: auto condition cleared")
        end
        auto_alert_active = false
    end
end

-- =============================================================
-- MAIN LOOP
-- =============================================================

function update()
    check_manual_switch()
    check_auto_condition()
    recompute_alert_state()

    set_relay(alert_active)

    if alert_active ~= last_alert_state then
        last_alert_state = alert_active

        if alert_active then
            if manual_alert_active then
                gcs:send_text(0, "ALERT ON: manual switch HIGH")
            else
                gcs:send_text(0, "ALERT ON: auto condition")
            end
        else
            gcs:send_text(5, "ALERT OFF")
        end
    end

    return update, UPDATE_RATE_MS
end

-- =============================================================
-- STARTUP
-- =============================================================

set_relay(false)

alert_switch = rc:find_channel_for_option(ALERT_SWITCH_OPTION)

if alert_switch then
    gcs:send_text(5, "ALERT: switch found on RCx_OPTION=" .. tostring(ALERT_SWITCH_OPTION))
else
    gcs:send_text(1, "ALERT ERROR: no channel set to RCx_OPTION=" ..
        tostring(ALERT_SWITCH_OPTION))
end

gcs:send_text(5, "ALERT: LOW=AUTO, MID=FORCE OFF, HIGH=FORCE ON")
gcs:send_text(5, "ALERT: relay function=" .. tostring(RELAY_FUNCTION) ..
    "  ON_PWM=" .. tostring(RELAY_ON_PWM) ..
    "  OFF_PWM=" .. tostring(RELAY_OFF_PWM))

return update, UPDATE_RATE_MS