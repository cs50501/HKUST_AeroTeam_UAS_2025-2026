-- =============================================================
-- PUMP CONTROL - Manual + LiDAR + WP4-to-WP5 Gate
-- ArduPlane Lua
--
-- CH9 LOW  = Force pump OFF
-- CH9 MID  = AUTO: pump controlled by LiDAR only between WP4 and WP5
-- CH9 HIGH = Manual pump ON
--
-- Params:
-- RC9_OPTION = 300
-- SERVO9_FUNCTION = 94
-- Pump ESC on AUX1 / SERVO9
-- =============================================================

local RC_SWITCH_OPTION    = 300
local PUMP_SERVO_FUNCTION = 94

local PUMP_OFF_PWM        = 1500
local PUMP_ON_PWM         = 2000

local RANGEFINDER_DOWN    = 25
local ALT_THRESHOLD_CM    = 200

local DROP_START_WP       = 14
local DROP_END_WP         = 15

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

local function set_pump_pwm(pwm)
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, pwm)
end

local function get_wp()
    local wp = mission:get_current_nav_index()
    if wp == nil then
        return -1
    end
    return wp
end

local function in_drop_zone(wp)
    return wp >= DROP_START_WP and wp < DROP_END_WP
end

function update()
    if not pump_switch then
        pump_switch = rc:find_channel_for_option(RC_SWITCH_OPTION)

        if not pump_switch then
            set_pump_pwm(PUMP_OFF_PWM)
            warning("No RC switch found. Set RC9_OPTION = 300 and reboot.")
            return update, 1000
        else
            status("RC switch found")
        end
    end

    if millis() - start_time < ARM_DELAY_MS then
        set_pump_pwm(PUMP_OFF_PWM)
        set_state(99, "ESC arming delay — pump OFF")
        return update, UPDATE_RATE_MS
    end

    local pos = pump_switch:get_aux_switch_pos()
    -- 0 = LOW, 1 = MID, 2 = HIGH

    if pos == 1 then
        set_pump_pwm(PUMP_OFF_PWM)
        set_state(0, "CH9 MID: FORCE OFF")
        return update, UPDATE_RATE_MS
    end

    if pos == 2 then
        set_pump_pwm(PUMP_ON_PWM)
        set_state(2, "CH9 HIGH: MANUAL ON")
        return update, UPDATE_RATE_MS
    end

    -- CH9 MID: WP4-to-WP5 + LiDAR AUTO mode
    local wp = get_wp()

    if not in_drop_zone(wp) then
        set_pump_pwm(PUMP_OFF_PWM)
        set_state(20, "AUTO: outside WP4-WP5, WP=" .. wp .. " — pump OFF")
        return update, UPDATE_RATE_MS
    end

    if not rangefinder:has_data_orient(RANGEFINDER_DOWN) then
        set_pump_pwm(PUMP_OFF_PWM)
        set_state(10, "AUTO: No LiDAR data — pump OFF")
        return update, UPDATE_RATE_MS
    end

    local dist_cm = rangefinder:distance_cm_orient(RANGEFINDER_DOWN)

    if dist_cm == nil or dist_cm <= 0 then
        set_pump_pwm(PUMP_OFF_PWM)
        set_state(11, "AUTO: Invalid LiDAR reading — pump OFF")
        return update, UPDATE_RATE_MS
    end

    if dist_cm < ALT_THRESHOLD_CM then
        set_pump_pwm(PUMP_ON_PWM)
        set_state(1, "AUTO: Pump ON — WP=" .. wp .. ", " .. dist_cm .. " cm")
    else
        set_pump_pwm(PUMP_OFF_PWM)
        set_state(3, "AUTO: Pump OFF — WP=" .. wp .. ", " .. dist_cm .. " cm")
    end

    return update, UPDATE_RATE_MS
end

set_pump_pwm(PUMP_OFF_PWM)
status("Loaded — CH9 LOW=OFF, MID=WP4-WP5 LiDAR AUTO, HIGH=Manual ON")
status("Pump allowed from WP4 until WP5")
status("LiDAR threshold = " .. ALT_THRESHOLD_CM .. " cm")

return update, UPDATE_RATE_MS