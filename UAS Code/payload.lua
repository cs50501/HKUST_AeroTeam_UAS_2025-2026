-- =============================================================
-- Payload Dispersion System for ArduPlane
--
-- Mission Rules:
-- 1. Aircraft descends to DROP_ALT (6m AGL / 20 feet) before P1
-- 2. Start dispensing water BEFORE reaching P1
-- 3. Continue dispensing UNTIL passing P2
-- 4. Stop dispensing BEFORE passing P3
-- 5. Return to navigation altitude AGL
--
-- Waypoint Requirements (set in mission):
-- P1 = first drop point (start dispensing here or before)
-- P2 = end drop point (stop dispensing after this)
-- P3 = safety cutoff point (pump MUST be off)
--
-- Pump Control:
-- The pump is treated as a motor (ESC controlled).
-- Set one of your SERVOx_FUNCTION = 74 (Motor8) or similar unused motor function.
-- PWM: 1000 = OFF (motors disarm), 1800 = full throttle (pump max flow)
--
-- Source: https://ardupilot.org/plane/docs/common-lua-scripts.html
-- =============================================================

-- Servo function numbers from SERVOx_FUNCTION parameter list
-- Source: ardupilot.org/plane/docs/common-rcoutput-mapping.html
-- Motor functions range from 33-36 (Motor1-4 main), 73-76 (Motor5-8 aux)
-- We'll use Motor4 (function 36) or Motor8 (function 76) for the pump.
-- CHANGE THIS TO MATCH YOUR ACTUAL SERVO FUNCTION ASSIGNMENT
local PUMP_SERVO_FUNCTION = 74  -- Example: Motor7 function number. SET THIS TO YOUR PUMP'S FUNCTION!

-- PWM values for pump control
local PUMP_OFF = 1000   -- Minimum PWM, motor off (no water flow)
local PUMP_ON  = 1800   -- Maximum PWM, pump at full power

-- Altitude limits (meters AGL - Above Ground Level)
-- 6 meters = ~20 feet (matches requirement)
-- Source: Mission rules specify "no greater than 20ft AGL"
local DROP_ALT = 6.0

-- State tracking
local dispensing = false         -- Current pump state
local last_wp = -1              -- Last waypoint index we saw
local dispensing_started = false -- Flag: have we started dispensing in this cycle?

-- =============================================================
-- CONFIGURATION: Update these waypoint indices to match your mission!
-- The mission judge will provide P1, P2, P3 waypoint numbers.
-- Count from 0 (Home) or 1 depending on your Mission Planner setup.
-- =============================================================
local P1 = 5  -- DROP POINT 1: Start dispensing at/before this waypoint
local P2 = 6  -- DROP POINT 2: End dispensing after this waypoint
local P3 = 7  -- SAFETY CUTOFF: Pump MUST be off before reaching this

-- =============================================================
-- FUNCTION: pump_on
-- Activates the pump by setting servo to PUMP_ON PWM value.
-- Uses servo.set_output(function_number, pwm) to control by servo function.
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
--         (Servo Channels section: "servo.set_output")
-- =============================================================
local function pump_on()
    servo.set_output(PUMP_SERVO_FUNCTION, PUMP_ON)
    dispensing = true
    gcs:send_text(5, "Pump ON")  -- Severity 5 = NOTICE
end

-- =============================================================
-- FUNCTION: pump_off
-- Deactivates the pump by setting servo to PUMP_OFF PWM value.
-- =============================================================
local function pump_off()
    servo.set_output(PUMP_SERVO_FUNCTION, PUMP_OFF)
    dispensing = false
    gcs:send_text(5, "Pump OFF")  -- Severity 5 = NOTICE
end

-- =============================================================
-- FUNCTION: altitude_ok
-- Checks if the aircraft is at or below DROP_ALT.
-- ahrs:get_hagl() returns height above ground level in meters, or nil.
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
--         (AHRS section: "get_hagl() - Returns nil, or the latest
--          altitude estimate above ground level in meters")
-- =============================================================
local function altitude_ok()
    local hagl = ahrs:get_hagl()
    if hagl and hagl <= DROP_ALT then
        return true
    end
    return false
end

-- =============================================================
-- FUNCTION: get_ground_speed
-- Calculates horizontal ground speed (ignoring vertical velocity).
-- ahrs:groundspeed_vector() returns a Vector3f with x, y, z components.
-- x = north velocity, y = east velocity, z = down velocity (vertical).
-- We compute sqrt(x² + y²) to ignore vertical component.
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
--         (AHRS section)
-- =============================================================
local function get_ground_speed()
    local v = ahrs:groundspeed_vector()
    if v then
        -- Horizontal speed = sqrt(north_vel² + east_vel²)
        return math.sqrt(v:x() * v:x() + v:y() * v:y())
    end
    return 0
end

-- =============================================================
-- FUNCTION: check_waypoints
-- Monitors current waypoint and decides pump state.
-- mission:get_current_nav_index() returns the current navigation waypoint index.
-- Source: Used in official ArduPilot applet advance-wp.lua
--
-- Logic:
--   - If between P1 and P2 AND altitude is OK: turn pump ON
--   - If at or past P3: turn pump OFF (safety cutoff)
--   - If past P2 but before P3: keep pump OFF (no intermediate on)
--
-- Note: The waypoint index increases monotonically, so once we pass P2,
-- we won't go back. This simplifies the logic.
-- =============================================================
local function check_waypoints()
    local wp = mission:get_current_nav_index()
    
    -- Log waypoint changes
    if wp ~= last_wp then
        gcs:send_text(5, "Waypoint " .. wp)
        last_wp = wp
    end

    -- DISPENSING LOGIC
    if wp >= P1 and wp < P2 then
        -- We are between P1 and P2 (inclusive start, exclusive end)
        if altitude_ok() and not dispensing then
            pump_on()
            dispensing_started = true
        elseif not altitude_ok() and dispensing then
            -- If we lose altitude (e.g., sudden lift), keep pump on
            -- since we're still in the drop zone. Only turn off at P2/P3.
        end
    elseif wp >= P2 and wp < P3 then
        -- We have passed P2 but not yet reached P3
        -- Ensure pump is off (safety before P3 shutoff)
        if dispensing then
            pump_off()
        end
    elseif wp >= P3 then
        -- We have reached or passed P3: HARD STOP
        -- Pump must be completely off for safety
        if dispensing then
            pump_off()
        end
    end
    
    -- Optional: Log current ground speed for tuning
    -- local speed = get_ground_speed()
    -- gcs:send_text(6, string.format("Speed: %.1f m/s", speed))
end

-- =============================================================
-- MAIN UPDATE LOOP
-- Called every 100ms (10 Hz) by the scheduler.
-- Returns the function reference and delay (in milliseconds).
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
--         (Sample Script section, return pattern)
-- =============================================================
function update()
    check_waypoints()
    return update, 100
end

-- =============================================================
-- SCHEDULE FIRST CALL
-- Start the update loop 100ms after the script loads.
-- Source: ardupilot.org/plane/docs/common-lua-scripts.html
-- =============================================================
return update, 100