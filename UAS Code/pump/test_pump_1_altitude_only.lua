local PUMP_SERVO_FUNCTION = 94
local PUMP_OFF_PWM        = 1500
local PUMP_ON_PWM         = 2000
local RANGEFINDER_DOWN    = 25
local ALT_THRESHOLD_CM    = 75
local UPDATE_RATE_MS      = 500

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

function update()
    if not rangefinder:has_data_orient(RANGEFINDER_DOWN) then
        pump_off()
        set_state(10, "No LiDAR data")
        return update, UPDATE_RATE_MS
    end

    local dist_cm = rangefinder:distance_cm_orient(RANGEFINDER_DOWN)

    if dist_cm == nil or dist_cm <= 0 then
        pump_off()
        set_state(11, "Invalid reading: " .. tostring(dist_cm))
        return update, UPDATE_RATE_MS
    end

    if dist_cm < ALT_THRESHOLD_CM then
        pump_on()
        set_state(1, "Pump ON  — " .. dist_cm .. " cm < " .. ALT_THRESHOLD_CM .. " cm")
    else
        pump_off()
        set_state(2, "Pump OFF — " .. dist_cm .. " cm > " .. ALT_THRESHOLD_CM .. " cm")
    end

    return update, UPDATE_RATE_MS
end

pump_off()
status("LIDAR PUMP LOADED — threshold " .. ALT_THRESHOLD_CM .. " cm")

return update, UPDATE_RATE_MS