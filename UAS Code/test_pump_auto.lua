-- =============================================================
-- PUMP AUTO TIMER TEST SCRIPT for ArduPlane
-- =============================================================
--
-- PURPOSE:
--   Fully automatic timed pump test. No RC switch needed.
--   Runs a two-cycle test sequence automatically after boot.
--   Simulates two payload drops as required by the competition
--   (T5.2.1 requires at least two releases per flight).
--
-- TEST SEQUENCE (starts automatically after boot):
--   T+0s  : Script loads, pump confirmed OFF
--   T+10s : Countdown begins in GCS
--   T+10s : Pump ON  (1st drop simulation)
--   T+15s : Pump OFF (between drops)
--   T+20s : Pump ON  (2nd drop simulation)
--   T+25s : Pump OFF (test complete)
--
-- HOW TO USE:
--   1. Position catch bucket under pump nozzle
--   2. Fill water container with test water
--   3. Power on flight controller
--   4. Connect Mission Planner → Messages tab
--   5. Watch GCS countdown — step back from aircraft
--   6. Test runs automatically, no input needed
--   7. Check GCS for pass/fail summary at end
--
-- SETUP (do this in Mission Planner before running):
--   Set SERVOx_FUNCTION = 94 on your pump output pin
--   e.g. if pump ESC is on SERVO6: set SERVO6_FUNCTION = 94
--
-- CONFIGURATION NOTES:
--   PUMP_SERVO_FUNCTION = 94  (Scripting1 output — confirmed working)
--   PUMP_OFF_PWM        = 1500 (servo-type ESC neutral = stopped)
--   PUMP_ON_PWM         = 2000 (servo-type ESC max = full pump power)
--
-- =============================================================

-- =====================================================
-- CONFIGURATION — CHANGE THESE TO MATCH YOUR SETUP
-- =====================================================

-- Servo function for pump output pin (must match SERVOx_FUNCTION in params)
-- 94 = Scripting1 output — confirmed working on this hardware
local PUMP_SERVO_FUNCTION = 94

-- PWM values
-- 1500 = neutral/stopped for servo-type ESC (do not go below this)
-- 2000 = full forward for servo-type ESC
local PUMP_OFF_PWM = 1500
local PUMP_ON_PWM  = 2000

-- Timing configuration (all values in milliseconds)
local BOOT_DELAY_MS    = 10000  -- wait after boot before starting (10 seconds)
local PUMP_ON_MS       = 5000   -- how long each pump ON cycle lasts (5 seconds)
local PUMP_BETWEEN_MS  = 5000   -- gap between first and second drop (5 seconds)

-- Update rate
local UPDATE_RATE_MS = 100  -- 10 Hz

-- =====================================================
-- TEST STATES
-- =====================================================
-- The test moves through these states in order:
--   WAITING   → sitting at boot, counting down before test starts
--   DROP_1    → first pump ON cycle
--   BETWEEN   → pump OFF between the two drops
--   DROP_2    → second pump ON cycle
--   DONE      → test complete, pump permanently off

local STATE_WAITING = "WAITING"
local STATE_DROP_1  = "DROP_1"
local STATE_BETWEEN = "BETWEEN"
local STATE_DROP_2  = "DROP_2"
local STATE_DONE    = "DONE"

-- =====================================================
-- STATE VARIABLES
-- =====================================================

local current_state    = STATE_WAITING
local state_start_ms   = nil   -- millis() when current state began
local pump_active      = false
local last_countdown   = -1    -- last whole-second countdown shown (avoid log spam)

-- =====================================================
-- HELPERS
-- =====================================================

local function status(msg)
    gcs:send_text(5, "PUMP AUTO TEST: " .. msg)
end

local function warning(msg)
    gcs:send_text(2, "PUMP AUTO TEST WARNING: " .. msg)
end

local function alert(msg)
    gcs:send_text(0, "PUMP AUTO TEST: " .. msg)
end

-- =====================================================
-- PUMP CONTROL
-- =====================================================

local function pump_on()
    if pump_active then return end
    servo.set_output(PUMP_SERVO_FUNCTION, PUMP_ON_PWM)
    pump_active = true
    status("Pump ON (" .. PUMP_ON_PWM .. " PWM)")
end

local function pump_off()
    if not pump_active then return end
    servo.set_output(PUMP_SERVO_FUNCTION, PUMP_OFF_PWM)
    pump_active = false
    status("Pump OFF (" .. PUMP_OFF_PWM .. " PWM)")
end

local function force_pump_off()
    -- Always sets pump off regardless of pump_active flag
    -- Used at startup and end of test for safety
    servo.set_output(PUMP_SERVO_FUNCTION, PUMP_OFF_PWM)
    pump_active = false
end

-- =====================================================
-- STATE TRANSITIONS
-- =====================================================

local function enter_state(new_state)
    current_state  = new_state
    state_start_ms = millis()
    last_countdown = -1  -- reset countdown display for new state
end

local function elapsed_ms()
    return millis() - state_start_ms
end

-- =====================================================
-- MAIN UPDATE
-- =====================================================

function update()

    -- STATE: WAITING
    -- Sit here for BOOT_DELAY_MS, showing a countdown, then start DROP_1
    if current_state == STATE_WAITING then
        local remaining_ms  = BOOT_DELAY_MS - elapsed_ms()
        local remaining_sec = math.ceil(remaining_ms / 1000)

        -- Show countdown once per second
        if remaining_sec ~= last_countdown and remaining_sec >= 0 then
            last_countdown = remaining_sec
            if remaining_sec > 0 then
                status("Starting in " .. remaining_sec .. "s — step back from aircraft")
            end
        end

        if elapsed_ms() >= BOOT_DELAY_MS then
            status("--- TEST STARTING ---")
            status("DROP 1: Pump ON for " .. (PUMP_ON_MS / 1000) .. " seconds")
            pump_on()
            enter_state(STATE_DROP_1)
        end

    -- STATE: DROP_1
    -- Pump is ON. Wait for PUMP_ON_MS then move to BETWEEN.
    elseif current_state == STATE_DROP_1 then
        if elapsed_ms() >= PUMP_ON_MS then
            pump_off()
            status("Between drops — pump OFF for " .. (PUMP_BETWEEN_MS / 1000) .. " seconds")
            enter_state(STATE_BETWEEN)
        end

    -- STATE: BETWEEN
    -- Pump is OFF between drops. Wait for PUMP_BETWEEN_MS then start DROP_2.
    elseif current_state == STATE_BETWEEN then
        if elapsed_ms() >= PUMP_BETWEEN_MS then
            status("DROP 2: Pump ON for " .. (PUMP_ON_MS / 1000) .. " seconds")
            pump_on()
            enter_state(STATE_DROP_2)
        end

    -- STATE: DROP_2
    -- Second pump ON cycle. Wait for PUMP_ON_MS then finish.
    elseif current_state == STATE_DROP_2 then
        if elapsed_ms() >= PUMP_ON_MS then
            pump_off()
            enter_state(STATE_DONE)

            -- Print test summary
            alert("--- TEST COMPLETE ---")
            status("Two pump cycles completed successfully")
            status("Total ON time: " .. ((PUMP_ON_MS * 2) / 1000) .. " seconds")
            status("Check:")
            status("  1. Water flowed during both ON cycles")
            status("  2. Flow stopped cleanly during OFF period")
            status("  3. No drips or leaks after test ended")
            status("  4. ESC temperature acceptable")
        end

    -- STATE: DONE
    -- Test finished. Keep pump off permanently. Script stays loaded but idle.
    elseif current_state == STATE_DONE then
        force_pump_off()  -- continuously hold pump off as a safety measure
    end

    return update, UPDATE_RATE_MS
end

-- =====================================================
-- STARTUP
-- =====================================================

-- Safety: ensure pump starts OFF before anything else
force_pump_off()

status("=== PUMP AUTO TIMER TEST LOADED ===")
status("Servo function : " .. PUMP_SERVO_FUNCTION .. " (Scripting1)")
status("PWM OFF        : " .. PUMP_OFF_PWM)
status("PWM ON         : " .. PUMP_ON_PWM)
status("Boot delay     : " .. (BOOT_DELAY_MS   / 1000) .. "s")
status("Each drop time : " .. (PUMP_ON_MS      / 1000) .. "s")
status("Between drops  : " .. (PUMP_BETWEEN_MS / 1000) .. "s")
status("Waiting " .. (BOOT_DELAY_MS / 1000) .. "s before start — position catch bucket now")

-- Initialise state timer
enter_state(STATE_WAITING)

return update, UPDATE_RATE_MS
