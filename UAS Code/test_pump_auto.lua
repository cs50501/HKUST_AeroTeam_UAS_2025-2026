-- =============================================================
-- SIMPLE PUMP AUTO TIMER TEST SCRIPT for ArduPlane
-- =============================================================

local PUMP_SERVO_FUNCTION = 94

local PUMP_OFF_PWM = 1500
local PUMP_ON_PWM  = 2000

local UPDATE_RATE_MS = 100

local BOOT_DELAY_MS   = 10000
local PUMP_ON_MS      = 5000
local PUMP_BETWEEN_MS = 5000

local elapsed_total_ms = 0
local last_phase = -1

local function status(msg)
    gcs:send_text(5, "PUMP AUTO TEST: " .. msg)
end

local function pump_on()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_ON_PWM)
end

local function pump_off()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_OFF_PWM)
end

local function set_phase(phase, msg)
    if phase ~= last_phase then
        last_phase = phase
        status(msg)
    end
end

function update()
    elapsed_total_ms = elapsed_total_ms + UPDATE_RATE_MS

    if elapsed_total_ms < BOOT_DELAY_MS then
        pump_off()
        local remaining_sec = math.floor((BOOT_DELAY_MS - elapsed_total_ms) / 1000)
        set_phase(remaining_sec + 100, "Starting in " .. remaining_sec .. "s")

    elseif elapsed_total_ms < BOOT_DELAY_MS + PUMP_ON_MS then
        pump_on()
        set_phase(1, "DROP 1: Pump ON")

    elseif elapsed_total_ms < BOOT_DELAY_MS + PUMP_ON_MS + PUMP_BETWEEN_MS then
        pump_off()
        set_phase(2, "Between drops: Pump OFF")

    elseif elapsed_total_ms < BOOT_DELAY_MS + PUMP_ON_MS + PUMP_BETWEEN_MS + PUMP_ON_MS then
        pump_on()
        set_phase(3, "DROP 2: Pump ON")

    else
        pump_off()
        set_phase(4, "TEST COMPLETE: Pump OFF")
    end

    return update, UPDATE_RATE_MS
end

pump_off()
status("Loaded. Automatic pump test will start after 10s.")

return update, UPDATE_RATE_MS