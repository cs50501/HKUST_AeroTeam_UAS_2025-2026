-- =============================================================
-- PUMP + RELAY CONTROL - Manual + LiDAR + Multiple Drop Zones
-- ArduPlane Lua
--
-- CH9 LOW  = AUTO: pump + relay controlled by LiDAR inside drop zones
-- CH9 MID  = Force pump + relay OFF
-- CH9 HIGH = Manual pump + relay ON
--
-- Params:
-- RC9_OPTION = 300
-- SERVO9_FUNCTION  = 94   -- Pump ESC
-- SERVO10_FUNCTION = 95   -- Relay switch
-- =============================================================

local RC_SWITCH_OPTION    = 300

local PUMP_SERVO_FUNCTION = 94
local RELAY_FUNCTION      = 95

local PUMP_OFF_PWM        = 1500
local PUMP_ON_PWM         = 2000

local RELAY_OFF_PWM       = 1500
local RELAY_ON_PWM        = 1100   -- A ON. Change to 2000 for B ON.

local RANGEFINDER_DOWN    = 25
local ALT_THRESHOLD_CM    = 200

local DROP_ZONES = {
    { start_wp = 14, end_wp = 15 },
    { start_wp = 28, end_wp = 29 },
}

local UPDATE_RATE_MS      = 100
local ARM_DELAY_MS        = 5000

local pump_switch = nil
local last_state = -1
local start_time = millis()

local function status(msg)
    gcs:send_text(5, "PUMP: " .. msg)
end

local function warning(msg)
    gcs:send_text(2, "PUMP WARNING: " .. msg)
end

local function set_state(state, msg)
    if state ~= last_state then
        last_state = state
        status(msg)
    end
end

local function set_outputs(pump_on)
    if pump_on then
        SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_ON_PWM)
        SRV_Channels:set_output_pwm(RELAY_FUNCTION, RELAY_ON_PWM)
    else
        SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_OFF_PWM)
        SRV_Channels:set_output_pwm(RELAY_FUNCTION, RELAY_OFF_PWM)
    end
end

local function get_wp()
    local wp = mission:get_current_nav_index()
    if wp == nil then
        return -1
    end
    return wp
end

local function in_drop_zone(wp)
    for i = 1, #DROP_ZONES do
        local zone = DROP_ZONES[i]
        if wp >= zone.start_wp and wp < zone.end_wp then
            return true, i
        end
    end

    return false, -1
end

function update()
    if not pump_switch then
        pump_switch = rc:find_channel_for_option(RC_SWITCH_OPTION)

        if not pump_switch then
            set_outputs(false)
            warning("No RC switch found. Set RC9_OPTION = 300 and reboot.")
            return update, 1000
        else
            status("RC switch found")
        end
    end

    if millis() - start_time < ARM_DELAY_MS then
        set_outputs(false)
        set_state(99, "ESC arming delay — pump + relay OFF")
        return update, UPDATE_RATE_MS
    end

    local pos = pump_switch:get_aux_switch_pos()
    -- 0 = LOW, 1 = MID, 2 = HIGH

    -- CH9 MID: force OFF
    if pos == 1 then
        set_outputs(false)
        set_state(0, "CH9 MID: FORCE OFF")
        return update, UPDATE_RATE_MS
    end

    -- CH9 HIGH: manual ON
    if pos == 2 then
        set_outputs(true)
        set_state(2, "CH9 HIGH: MANUAL ON")
        return update, UPDATE_RATE_MS
    end

    -- CH9 LOW: AUTO mode
    local wp = get_wp()
    local allowed, zone_id = in_drop_zone(wp)

    if not allowed then
        set_outputs(false)
        set_state(20, "AUTO: outside drop zones, WP=" .. wp .. " — OFF")
        return update, UPDATE_RATE_MS
    end

    if not rangefinder:has_data_orient(RANGEFINDER_DOWN) then
        set_outputs(false)
        set_state(10, "AUTO: No LiDAR data — OFF")
        return update, UPDATE_RATE_MS
    end

    local dist_cm = rangefinder:distance_cm_orient(RANGEFINDER_DOWN)

    if dist_cm == nil or dist_cm <= 0 then
        set_outputs(false)
        set_state(11, "AUTO: Invalid LiDAR reading — OFF")
        return update, UPDATE_RATE_MS
    end

    if dist_cm < ALT_THRESHOLD_CM then
        set_outputs(true)
        set_state(1, "AUTO: Pump + relay ON — zone=" .. zone_id .. ", WP=" .. wp .. ", " .. dist_cm .. " cm")
    else
        set_outputs(false)
        set_state(3, "AUTO: Pump + relay OFF — zone=" .. zone_id .. ", WP=" .. wp .. ", " .. dist_cm .. " cm")
    end

    return update, UPDATE_RATE_MS
end

set_outputs(false)
status("Loaded — CH9 LOW=Multi-zone LiDAR AUTO, MID=OFF, HIGH=Manual ON")
status("Relay follows pump. RELAY_ON_PWM = " .. RELAY_ON_PWM)
status("Drop zones loaded: " .. #DROP_ZONES)
status("LiDAR threshold = " .. ALT_THRESHOLD_CM .. " cm")

return update, UPDATE_RATE_MS