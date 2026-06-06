-- =============================================================
-- WAYPOINT-BASED PUMP CONTROL - ArduPlane Lua
-- Pump ON from PUMP_ON_WP until before/at PUMP_OFF_WP
-- =============================================================

local PUMP_SERVO_FUNCTION = 94
local PUMP_OFF_PWM        = 1500
local PUMP_ON_PWM         = 2000
local UPDATE_RATE_MS      = 200

-- CHANGE THESE
local PUMP_ON_WP          = 1
local PUMP_OFF_WP         = 3

local pump_active = false
local last_state = -1

local function status(msg)
    gcs:send_text(5, "WP PUMP: " .. msg)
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
    local wp = mission:get_current_nav_index()

    if wp == nil then
        pump_off()
        set_state(10, "No mission/current WP")
        return update, UPDATE_RATE_MS
    end

    -- Pump ON between selected waypoint numbers
    if wp >= PUMP_ON_WP and wp < PUMP_OFF_WP then
        pump_on()
        set_state(1, "Pump ON at WP " .. wp)
    else
        pump_off()
        set_state(2, "Pump OFF at WP " .. wp)
    end

    return update, UPDATE_RATE_MS
end

pump_off()
status("LOADED — pump ON from WP " .. PUMP_ON_WP .. " to before WP " .. PUMP_OFF_WP)

return update, 1000