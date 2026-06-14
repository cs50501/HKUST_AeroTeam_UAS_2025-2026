-- Relay test using SERVO function 95
-- Set parameter:
-- SERVO10_FUNCTION = 95   -- if AUX CH2 = SERVO10 on your Pixhawk

local RELAY_FUNCTION = 95

local OFF_PWM = 1500
local A_ON_PWM = 1100
local B_ON_PWM = 2000

local state = 0
local UPDATE_MS = 3000

local function set_relay(pwm)
    SRV_Channels:set_output_pwm(RELAY_FUNCTION, pwm)
end

function update()
    if state == 0 then
        set_relay(OFF_PWM)
        gcs:send_text(6, "Relay test: OFF 1500us")

    elseif state == 1 then
        set_relay(A_ON_PWM)
        gcs:send_text(6, "Relay test: A ON 1100us")

    elseif state == 2 then
        set_relay(OFF_PWM)
        gcs:send_text(6, "Relay test: OFF 1500us")

    else
        set_relay(B_ON_PWM)
        gcs:send_text(6, "Relay test: B ON 2000us")
    end

    state = state + 1
    if state > 3 then
        state = 0
    end

    return update, UPDATE_MS
end

set_relay(OFF_PWM)
gcs:send_text(6, "Relay test loaded on function 95")
return update, 1000