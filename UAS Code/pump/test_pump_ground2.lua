-- =============================================================
-- PUMP MANUAL GROUND TEST - ArduPlane Lua
-- Pump on AUX1 / SERVO9 using Script Out 1
-- RC8 switch using Scripting1
-- =============================================================

local RC_SWITCH_OPTION    = 300   -- RC8_OPTION = 300 = Scripting1
local PUMP_SERVO_FUNCTION = 94    -- SERVO9_FUNCTION = 94 = Script Out 1

local PUMP_OFF_PWM        = 1500
local PUMP_ON_PWM         = 2000
local UPDATE_RATE_MS      = 100

local pump_switch = nil
local last_pos = -1
local pump_active = false

local function status(msg)
    gcs:send_text(5, "PUMP TEST: " .. msg)
end

local function warning(msg)
    gcs:send_text(2, "PUMP TEST WARNING: " .. msg)
end

local function pump_on()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_ON_PWM)
    pump_active = true
    status("Pump ON")
end

local function pump_off()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_OFF_PWM)
    pump_active = false
    status("Pump OFF")
end

function update()
    if not pump_switch then
        pump_switch = rc:find_channel_for_option(RC_SWITCH_OPTION)

        if not pump_switch then
            warning("No RC switch found. Set RC8_OPTION = 300 and reboot.")
            pump_off()
            return update, 1000
        else
            status("RC switch found")
        end
    end

    local pos = pump_switch:get_aux_switch_pos()
    -- 0 = LOW, 1 = MID, 2 = HIGH

    if pos ~= last_pos then
        last_pos = pos

        if pos == 2 then
            pump_on()
        else
            pump_off()
        end
    end

    return update, UPDATE_RATE_MS
end

status("Loaded")
status("Use RC8 HIGH = pump ON, LOW/MID = pump OFF")
pump_off()

return update, UPDATE_RATE_MS