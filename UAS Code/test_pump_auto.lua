-- =============================================================
-- PUMP AUTO TIMER TEST SCRIPT for ArduPlane
-- =============================================================
--
-- PURPOSE:
--   Fully automatic timed pump test. No RC switch needed.
--   Runs a two-cycle test sequence automatically after boot,
--   simulating two payload drops as required by the competition
--   (T5.2.1 requires at least two releases per flight).
--
-- KEY DIFFERENCE FROM pump_ground_test.lua:
--   This script uses SRV_Channels:set_output_pwm() instead of
--   servo.set_output(). Both target the same physical pin via
--   the SERVOx_FUNCTION parameter, but SRV_Channels was confirmed
--   working on this hardware where servo.set_output() did not work.
--
-- TEST SEQUENCE (starts automatically after boot):
--   T+0s  : Script loads, pump confirmed OFF
--   T+10s : DROP 1 — pump ON for 5 seconds
--   T+15s : Between drops — pump OFF for 5 seconds
--   T+20s : DROP 2 — pump ON for 5 seconds
--   T+25s : Test complete — pump OFF permanently
--
-- HOW TO USE:
--   1. Set SERVOx_FUNCTION = 94 on your pump output pin in Mission Planner
--      e.g. if pump ESC is wired to SERVO6: set SERVO6_FUNCTION = 94
--   2. Set SERVOx_MIN = 1000, SERVOx_MAX = 2000, SERVOx_TRIM = 1500
--   3. Position catch bucket under pump nozzle
--   4. Fill water container with test water
--   5. Upload this script to /APM/scripts/ on the SD card
--   6. Reboot flight controller
--   7. Connect Mission Planner → Messages tab to watch progress
--   8. Test runs automatically — no further input needed
--
-- SETUP NOTES:
--   SCR_ENABLE must be set to 1 in Mission Planner for scripts to run.
--   Reboot the flight controller after uploading the script.
--
-- PWM RANGE NOTE:
--   This ESC is servo-type, not motor-type:
--     1500 PWM = neutral / stopped (do NOT send below 1500 — causes ESC fault)
--     2000 PWM = full forward / pump at full power
--   Standard motor ESC range (1000–2000) does NOT apply here.
--
-- =============================================================

-- =====================================================
-- CONFIGURATION — CHANGE THESE TO MATCH YOUR SETUP
-- =====================================================

-- Servo function number for the pump output pin.
-- Must match SERVOx_FUNCTION on whichever servo rail pin your pump ESC is wired to.
-- 94 = Scripting1 servo output — confirmed working on this hardware.
-- ArduPlane routes the PWM signal to whichever physical pin has this function assigned.
local PUMP_SERVO_FUNCTION = 94

-- PWM values for pump control.
-- This ESC is servo-type: 1500 = stopped (neutral), 2000 = full power.
-- Do not set PUMP_OFF_PWM below 1500 — the ESC will fault.
local PUMP_OFF_PWM = 1500   -- pump stopped
local PUMP_ON_PWM  = 2000   -- pump at full power

-- How often the main update loop runs (milliseconds).
-- 100ms = 10 Hz. Each call to update() adds UPDATE_RATE_MS to elapsed_total_ms.
local UPDATE_RATE_MS = 100

-- =====================================================
-- TIMING CONFIGURATION
-- =====================================================

-- Time to wait after boot before the test begins (milliseconds).
-- 10000ms = 10 seconds. Use this time to step back from the aircraft
-- and confirm Mission Planner is showing messages.
local BOOT_DELAY_MS = 10000

-- How long each pump ON cycle runs (milliseconds).
-- 5000ms = 5 seconds per drop. Two drops = 10 seconds total ON time.
local PUMP_ON_MS = 5000

-- How long the pump stays OFF between the two drops (milliseconds).
-- 5000ms = 5 seconds. Simulates the gap between P2 of drop 1 and P1 of drop 2.
local PUMP_BETWEEN_MS = 5000

-- =====================================================
-- STATE VARIABLES
-- =====================================================

-- Tracks total time elapsed since script loaded (milliseconds).
-- Incremented by UPDATE_RATE_MS on every loop cycle.
-- Used to determine which phase of the test sequence is active.
local elapsed_total_ms = 0

-- Tracks the last logged phase number to avoid repeating the same
-- GCS message every 100ms. Only logs when the phase changes.
local last_phase = -1

-- =====================================================
-- HELPERS
-- =====================================================

-- Sends a message to Mission Planner Messages tab.
-- Severity 5 = NOTICE (white text in Mission Planner).
local function status(msg)
    gcs:send_text(5, "PUMP AUTO TEST: " .. msg)
end

-- =====================================================
-- PUMP CONTROL
-- =====================================================

-- Turns pump ON by setting the output to PUMP_ON_PWM.
-- Uses SRV_Channels:set_output_pwm(function_number, pwm).
-- ArduPlane finds whichever pin has SERVOx_FUNCTION = 94 and sends PWM there.
-- SOURCE: confirmed working on this hardware (servo.set_output did not work)
local function pump_on()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_ON_PWM)
end

-- Turns pump OFF by returning output to neutral (1500 PWM = stopped).
local function pump_off()
    SRV_Channels:set_output_pwm(PUMP_SERVO_FUNCTION, PUMP_OFF_PWM)
end

-- =====================================================
-- PHASE LOGGER
-- =====================================================

-- Logs a message to GCS only when the phase number changes.
-- This prevents the same message being printed every 100ms.
-- phase: a unique integer for each test phase
-- msg:   the message to display in Mission Planner
local function set_phase(phase, msg)
    if phase ~= last_phase then
        last_phase = phase
        status(msg)
    end
end

-- =====================================================
-- MAIN UPDATE LOOP
-- =====================================================
--
-- Called every UPDATE_RATE_MS (100ms) by the ArduPlane scheduler.
-- elapsed_total_ms counts up by 100 each cycle, acting as a simple timer.
--
-- The test phases are determined by comparing elapsed_total_ms against
-- cumulative time boundaries:
--
--   0ms         → BOOT_DELAY_MS              : waiting, pump OFF
--   BOOT_DELAY  → BOOT_DELAY + ON            : DROP 1, pump ON
--   +ON         → +ON + BETWEEN              : between drops, pump OFF
--   +BETWEEN    → +BETWEEN + ON              : DROP 2, pump ON
--   after that                               : test done, pump OFF
--
-- Returning (update, 100) reschedules this function every 100ms.
-- SOURCE: ardupilot.org/plane/docs/common-lua-scripts.html
-- =============================================================

function update()

    -- Increment elapsed time by one update interval each cycle
    elapsed_total_ms = elapsed_total_ms + UPDATE_RATE_MS

    -- PHASE: WAITING — boot delay before test starts
    if elapsed_total_ms < BOOT_DELAY_MS then
        pump_off()
        -- Calculate remaining seconds and show countdown (changes once per second)
        local remaining_sec = math.floor((BOOT_DELAY_MS - elapsed_total_ms) / 1000)
        -- Use remaining_sec + 100 as a unique phase number to trigger one log per second
        set_phase(remaining_sec + 100, "Starting in " .. remaining_sec .. "s")

    -- PHASE: DROP 1 — first pump ON cycle
    elseif elapsed_total_ms < BOOT_DELAY_MS + PUMP_ON_MS then
        pump_on()
        set_phase(1, "DROP 1: Pump ON for " .. (PUMP_ON_MS / 1000) .. "s")

    -- PHASE: BETWEEN DROPS — pump OFF between the two drops
    elseif elapsed_total_ms < BOOT_DELAY_MS + PUMP_ON_MS + PUMP_BETWEEN_MS then
        pump_off()
        set_phase(2, "Between drops: Pump OFF for " .. (PUMP_BETWEEN_MS / 1000) .. "s")

    -- PHASE: DROP 2 — second pump ON cycle
    elseif elapsed_total_ms < BOOT_DELAY_MS + PUMP_ON_MS + PUMP_BETWEEN_MS + PUMP_ON_MS then
        pump_on()
        set_phase(3, "DROP 2: Pump ON for " .. (PUMP_ON_MS / 1000) .. "s")

    -- PHASE: DONE — both drops complete, pump off permanently
    else
        pump_off()
        set_phase(4, "TEST COMPLETE: Pump OFF — check flow and ESC temperature")
    end

    -- Reschedule this function to run again after UPDATE_RATE_MS
    return update, UPDATE_RATE_MS
end

-- =====================================================
-- STARTUP
-- =====================================================

-- Safety: force pump OFF immediately on script load before anything else runs.
-- This ensures the ESC starts in a known safe state regardless of previous state.
pump_off()

-- Log configuration to GCS so it can be verified in Mission Planner Messages tab
status("=== PUMP AUTO TIMER TEST LOADED ===")
status("Servo function : " .. PUMP_SERVO_FUNCTION .. " (Scripting1 output)")
status("PWM OFF        : " .. PUMP_OFF_PWM .. " (ESC neutral/stopped)")
status("PWM ON         : " .. PUMP_ON_PWM  .. " (ESC full power)")
status("Boot delay     : " .. (BOOT_DELAY_MS   / 1000) .. "s")
status("Each drop time : " .. (PUMP_ON_MS      / 1000) .. "s")
status("Between drops  : " .. (PUMP_BETWEEN_MS / 1000) .. "s")
status("Waiting " .. (BOOT_DELAY_MS / 1000) .. "s before start — position catch bucket now")

-- Schedule the first call to update() 100ms after script loads
return update, UPDATE_RATE_MS
