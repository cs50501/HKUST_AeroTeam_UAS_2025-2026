local PUMP_SERVO_FUNCTION = 94
local PUMP_OFF_PWM        = 1500
local PUMP_ON_PWM         = 2000

local RANGEFINDER_DOWN    = 25
local ALT_THRESHOLD_CM    = 150
local UPDATE_RATE_MS      = 500

-- CHANGE THESE:
-- Mission item numbers in Mission Planner
-- Usually Home = 0, first waypoint = 1
local DROP_START_WP       = 1
local DROP_END_WP         = 3

local pump_active = false
local last_state  = -1

local function status(msg)
    gcs:send_text(5, "LIDAR PUMP: " .. msg)
end

local function set_state(state, msg)
    if state ~= last_state then
        last_state = state
        status(msg)
    end
end

local function pump_on()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_ON_PWM)
    pump_active = true
end

local function pump_off()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_OFF_PWM)
    pump_active = false
end

local function in_drop_waypoint_zone()
    local wp = mission:get_current_nav_index()

    if wp == nil then
        return false, -1
    end

    return wp >= DROP_START_WP and wp < DROP_END_WP, wp
end

function update()
    local in_zone, current_wp = in_drop_waypoint_zone()

    if not in_zone then
        pump_off()
        set_state(20, "Pump OFF — outside drop WP zone, current WP: " .. tostring(current_wp))
        return update, UPDATE_RATE_MS
    end

    if not rangefinder:has_data_orient(RANGEFINDER_DOWN) then
        pump_off()
        set_state(10, "Pump OFF — no LiDAR data, current WP: " .. tostring(current_wp))
        return update, UPDATE_RATE_MS
    end

    local dist_cm = rangefinder:distance_cm_orient(RANGEFINDER_DOWN)

    if dist_cm == nil or dist_cm <= 0 then
        pump_off()
        set_state(11, "Pump OFF — invalid LiDAR: " .. tostring(dist_cm))
        return update, UPDATE_RATE_MS
    end

    if dist_cm < ALT_THRESHOLD_CM then
        pump_on()
        set_state(1, "Pump ON — WP " .. current_wp .. ", " .. dist_cm .. " cm < " .. ALT_THRESHOLD_CM .. " cm")
    else
        pump_off()
        set_state(2, "Pump OFF — WP " .. current_wp .. ", " .. dist_cm .. " cm > " .. ALT_THRESHOLD_CM .. " cm")
    end

    return update, UPDATE_RATE_MS
end

pump_off()
status("LOADED — WP zone " .. DROP_START_WP .. " to " .. DROP_END_WP .. ", threshold " .. ALT_THRESHOLD_CM .. " cm")

return update, UPDATE_RATE_MS