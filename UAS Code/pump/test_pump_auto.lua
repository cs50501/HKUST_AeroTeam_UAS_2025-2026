-- =============================================================
-- LIDAR PUMP TEST - ArduPlane Lua
-- Fixed version: uses return update(), 1000 on startup
-- so the script actually runs its first loop on load.
-- =============================================================

local PUMP_SERVO_FUNCTION = 94
local PUMP_OFF_PWM        = 1500
local PUMP_ON_PWM         = 2000
local RANGEFINDER_DOWN    = 25     -- orientation constant for downward-facing
local ALT_THRESHOLD_M     = 0.75
local UPDATE_RATE_MS      = 500

local pump_active = false
local last_state  = -1
local loop_count  = 0

local function status(msg)
    gcs:send_text(0, "LIDAR PUMP: " .. msg)
end

local function pump_on()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_ON_PWM)
    pump_active = true
end

local function pump_off()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_OFF_PWM)
    pump_active = false
end

local function set_state(state, msg)
    if state ~= last_state then
        last_state = state
        status(msg)
    end
end

function update()
    loop_count = loop_count + 1

    -- Heartbeat every 5 seconds so you know script is alive
    if loop_count % 10 == 0 then
        status("script alive — loop " .. loop_count)
    end

    -- Check how many rangefinder sensors are detected
    local sensor_count = rangefinder:num_sensors()
    if sensor_count == 0 then
        pump_off()
        set_state(10, "No rangefinder found — check RNGFND1_TYPE")
        return update, UPDATE_RATE_MS
    end

    -- Check if downward-facing data is available
    if not rangefinder:has_data_orient(RANGEFINDER_DOWN) then
        pump_off()
        set_state(11, "No downward data — check RNGFND1_ORIENT = 25")
        return update, UPDATE_RATE_MS
    end

    -- Read distance in metres
    local alt_m = rangefinder:distance_orient(RANGEFINDER_DOWN)
    if alt_m == nil or alt_m <= 0 then
        pump_off()
        set_state(12, "Invalid LiDAR reading")
        return update, UPDATE_RATE_MS
    end

    -- Pump logic
    if alt_m < ALT_THRESHOLD_M then
        pump_on()
        set_state(1, string.format("LiDAR %.2f m < %.2f m — Pump ON", alt_m, ALT_THRESHOLD_M))
    else
        pump_off()
        set_state(2, string.format("LiDAR %.2f m >= %.2f m — Pump OFF", alt_m, ALT_THRESHOLD_M))
    end

    return update, UPDATE_RATE_MS
end

-- Startup
pump_off()
status("LIDAR PUMP SCRIPT LOADED")
status("Threshold: below " .. ALT_THRESHOLD_M .. " m = Pump ON")
status("Checking RNGFND1_ORIENT = 25 and RNGFND1_TYPE...")

-- NOTE: return update() with brackets — calls first loop immediately
-- Without the () the script loads but never runs. This is the fix.
return update(), UPDATE_RATE_MS
