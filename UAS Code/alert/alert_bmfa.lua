-- =============================================================
-- LAND-AWAY RUNWAY ALERT - ArduPlane Lua
--
-- Purpose:
-- If aircraft lands away from the runway, turn ON light + buzzer.
-- If aircraft lands inside runway rectangle, keep them OFF.
--
-- Output setup:
--   SERVO9_FUNCTION  = 94   -- Script Out 1, light
--   SERVO10_FUNCTION = 95   -- Script Out 2, buzzer
--
-- Important:
--   HOME must be set at the centre of the runway / landing strip.
-- =============================================================

local LIGHT_FUNCTION  = 94
local BUZZER_FUNCTION = 95

local LIGHT_OFF_PWM   = 1000
local LIGHT_ON_PWM    = 2000
local BUZZER_OFF_PWM  = 1000
local BUZZER_ON_PWM   = 2000

-- =========================
-- CHANGE THESE VALUES
-- =========================

-- Full usable runway / grass strip size
local RUNWAY_LENGTH_M = 120      -- total runway length
local RUNWAY_WIDTH_M  = 30       -- total runway width

-- Runway direction in degrees.
-- 0   = North/South runway
-- 90  = East/West runway
-- 180 = South/North runway
-- 270 = West/East runway
local RUNWAY_HEADING_DEG = 90

-- GPS tolerance. Makes runway box slightly larger to avoid false trigger.
local GPS_MARGIN_M = 10

local UPDATE_RATE_MS = 1000

-- =========================
-- INTERNAL VARIABLES
-- =========================

local was_armed = false
local saw_flight = false
local alert_latched = false
local last_msg = ""

local function status(msg)
    if msg ~= last_msg then
        last_msg = msg
        gcs:send_text(5, "LAND-AWAY: " .. msg)
    end
end

local function alert_on()
    SRV_Channels:set_output_pwm(LIGHT_FUNCTION, LIGHT_ON_PWM)
    SRV_Channels:set_output_pwm(BUZZER_FUNCTION, BUZZER_ON_PWM)
end

local function alert_off()
    SRV_Channels:set_output_pwm(LIGHT_FUNCTION, LIGHT_OFF_PWM)
    SRV_Channels:set_output_pwm(BUZZER_FUNCTION, BUZZER_OFF_PWM)
end

local function deg_to_rad(deg)
    return deg * math.pi / 180.0
end

local function inside_runway_rectangle(pos, home)
    local distance = home:get_distance(pos)
    local bearing = home:get_bearing(pos)

    if distance == nil or bearing == nil then
        return false, 0, 0
    end

    -- ArduPilot bearing is centi-degrees, so convert to degrees
    local bearing_deg = bearing / 100.0

    local angle_diff_deg = bearing_deg - RUNWAY_HEADING_DEG
    local angle_rad = deg_to_rad(angle_diff_deg)

    -- Position resolved into runway axes
    local along_runway_m = distance * math.cos(angle_rad)
    local side_runway_m  = distance * math.sin(angle_rad)

    local max_along_m = (RUNWAY_LENGTH_M / 2.0) + GPS_MARGIN_M
    local max_side_m  = (RUNWAY_WIDTH_M  / 2.0) + GPS_MARGIN_M

    local inside =
        math.abs(along_runway_m) <= max_along_m and
        math.abs(side_runway_m)  <= max_side_m

    return inside, along_runway_m, side_runway_m
end

function update()

    -- Once triggered, stay ON until battery/power removed
    if alert_latched then
        alert_on()
        return update, UPDATE_RATE_MS
    end

    local armed = arming:is_armed()
    local flying = vehicle:get_likely_flying()

    if armed then
        was_armed = true
    end

    if flying then
        saw_flight = true
        alert_off()
        status("Flight detected, alert off")
        return update, UPDATE_RATE_MS
    end

    -- Before flight, keep alert off
    if not was_armed or not saw_flight then
        alert_off()
        return update, UPDATE_RATE_MS
    end

    -- Now aircraft has flown before and is no longer flying = landed/crashed/stopped
    if not ahrs:home_is_set() then
        alert_off()
        status("Home not set, cannot check runway")
        return update, UPDATE_RATE_MS
    end

    local pos = ahrs:get_position()
    local home = ahrs:get_home()

    if pos == nil or home == nil then
        alert_off()
        status("No GPS position/home")
        return update, UPDATE_RATE_MS
    end

    local inside, along_m, side_m = inside_runway_rectangle(pos, home)

    if inside then
        alert_off()
        status(string.format(
            "Landed on runway: along %.1fm, side %.1fm",
            along_m,
            side_m
        ))
    else
        alert_latched = true
        alert_on()
        status(string.format(
            "LANDED AWAY: along %.1fm, side %.1fm - ALERT ON",
            along_m,
            side_m
        ))
    end

    return update, UPDATE_RATE_MS
end

alert_off()
status("Script loaded")
return update, 1000