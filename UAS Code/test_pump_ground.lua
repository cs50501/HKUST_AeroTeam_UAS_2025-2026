-- =============================================================
-- PUMP GROUND TEST SCRIPT for ArduPlane
-- =============================================================
--
-- PURPOSE:
--   Simple RC-switch-controlled pump test for ground use.
--   No waypoints, no AHRS, no altitude checks.
--   Use this INSTEAD of payload_dispersion.lua during ground testing.
--   Revert to payload_dispersion.lua for actual flight missions.
--
-- SETUP (do this in Mission Planner before running):
--   1. Pick a spare RC channel on your transmitter (e.g. CH6 or CH7)
--   2. Set that channel's RCx_OPTION = 301  (Scripting2)
--      e.g. if using CH7: set RC7_OPTION = 301
--   3. Confirm your pump ESC is wired to the correct servo output
--      and PUMP_SERVO_FUNCTION below matches SERVOx_FUNCTION in your params
--      e.g. if pump is on SERVO8 and SERVO8_FUNCTION = 74 → PUMP_SERVO_FUNCTION = 74
--
-- HOW TO USE:
--   1. Power the aircraft (no props needed)
--   2. Connect Mission Planner → go to Messages tab to see log output
--   3. Upload this script to the autopilot's scripts folder
--   4. Reboot flight controller
--   5. Flip RC switch UP (HIGH) → pump turns ON
--   6. Flip RC switch DOWN (LOW) → pump turns OFF
--   7. Repeat as needed to verify pump response
--
-- WHAT TO CHECK DURING TEST:
--   ✓ Pump responds immediately to switch
--   ✓ No relay chatter or delayed response
--   ✓ GCS messages confirm ON/OFF transitions
--   ✓ Pump PWM OFF is actually stopping flow (no leak at 1000 PWM)
--   ✓ Pump PWM ON gives expected flow rate at 1800 PWM
--   ✓ No excessive current draw or heat on ESC
--
-- =============================================================

-- =====================================================
-- CONFIGURATION — CHANGE THESE TO MATCH YOUR SETUP
-- =====================================================

-- RC option number assigned to your test switch channel
-- RC7_OPTION = 301 → use 301 here
-- RC6_OPTION = 301 → use 301 here
-- Must match what you set in RCx_OPTION parameter
local RC_SWITCH_OPTION = 300   -- Scripting1 (change if using a different option number)

-- Servo function number matching your pump output
-- Must match SERVOx_FUNCTION on the servo rail pin your pump ESC is connected to
local PUMP_SERVO_FUNCTION = 94  -- Script1 — UPDATE THIS FOR YOUR SETUP

-- PWM values for pump
local PUMP_OFF_PWM = 1000   -- ESC armed but motor off (no flow)
local PUMP_ON_PWM  = 1800   -- Full pump power

-- How often the script checks the switch (milliseconds)
-- 100ms = 10 Hz. No need to change this.
local UPDATE_RATE_MS = 100

-- =====================================================
-- STATE
-- =====================================================

local pump_active    = false   -- current pump state
local last_switch_pos = -1     -- previous switch position (detect changes only)
local pump_switch    = nil     -- RC channel object, assigned at startup

-- =====================================================
-- HELPERS
-- =====================================================

local function status(msg)
    gcs:send_text(5, "PUMP TEST: " .. msg)
end

local function warning(msg)
    gcs:send_text(2, "PUMP TEST WARNING: " .. msg)
end

-- =====================================================
-- PUMP CONTROL
-- =====================================================

local function pump_on()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_ON_PWM)
    pump_active = true
    status("Pump ON  (" .. PUMP_ON_PWM .. " PWM)")
end

local function pump_off()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_OFF_PWM)
    pump_active = false
    status("Pump OFF (" .. PUMP_OFF_PWM .. " PWM)")
end

-- =====================================================
-- MAIN UPDATE
-- =====================================================

function update()

    -- Safety: always force pump off if switch cannot be read
    if not pump_switch then
        if pump_active then
            warning("RC switch lost — forcing pump OFF as safety measure")
            pump_off()
        end
        return update, UPDATE_RATE_MS
    end

    -- get_aux_switch_pos() returns: 0 = LOW, 1 = MID, 2 = HIGH
    local pos = pump_switch:get_aux_switch_pos()

    -- Only act on changes to avoid spamming the GCS log
    if pos == last_switch_pos then
        return update, UPDATE_RATE_MS
    end
    last_switch_pos = pos

    if pos == 2 then
        -- Switch HIGH → pump ON
        pump_on()

    elseif pos == 1 then
        -- Switch MID → pump OFF (treat middle as off for safety)
        if pump_active then
            status("Switch at MID — pump OFF")
            pump_off()
        end

    elseif pos == 0 then
        -- Switch LOW → pump OFF
        if pump_active then
            pump_off()
        end
    end

    return update, UPDATE_RATE_MS
end

-- =====================================================
-- STARTUP
-- =====================================================

-- Find the RC channel assigned to RC_SWITCH_OPTION
pump_switch = rc:find_channel_for_option(RC_SWITCH_OPTION)

-- Report startup state to GCS
if pump_switch then
    status("Loaded — RC switch found (option " .. RC_SWITCH_OPTION .. ")")
    status("Pump servo function: " .. PUMP_SERVO_FUNCTION)
    status("Flip switch HIGH to turn pump ON, LOW to turn OFF")
else
    warning("RC switch NOT found — set RCx_OPTION = " .. RC_SWITCH_OPTION .. " in params!")
    warning("Pump will NOT respond until switch is assigned and FC is rebooted")
end

-- Ensure pump starts OFF regardless
pump_off()

return update, UPDATE_RATE_MS
