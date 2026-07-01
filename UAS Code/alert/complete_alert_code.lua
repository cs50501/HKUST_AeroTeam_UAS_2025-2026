-- =============================================================
-- LAND-AWAY RUNWAY ALERT + MANUAL SWITCH - ArduPlane Lua
--
-- Light + buzzer are connected to the SAME relay output in parallel.
--
-- Manual switch:
--   CH12 LOW  = AUTO land-away detection
--   CH12 MID  = Force OFF / clear latch
--   CH12 HIGH = Force ON
--
-- Params:
--   RC12_OPTION      = 302
--   SERVO10_FUNCTION = 95   -- Relay output
--
-- Existing:
--   RC7_OPTION = 301  -- FTS
--   RC9_OPTION = 300  -- Pump
--
-- BMFA runway estimate:
--   Centre: 52.780705, -0.707407
--   Length: 280 m
--   Width:  40 m
--   Heading: approx 067 / 247 deg true
-- =============================================================

local ALERT_SWITCH_OPTION = 302

local ALERT_FUNCTION = 95

local ALERT_OFF_PWM = 1000
local ALERT_ON_PWM  = 2000

-- =============================================================
-- RUNWAY GEOMETRY
-- =============================================================

-- BMFA runway centre from your Google Maps screenshot
local RUNWAY_CENTER_LAT_E7 = 527807050     -- 52.780705 * 1e7
local RUNWAY_CENTER_LON_E7 = -7074070      -- -0.707407 * 1e7

local RUNWAY_LENGTH_M = 280
local RUNWAY_WIDTH_M  = 40

-- Approx true heading from your measured runway line.
-- 67 and 247 are effectively equivalent for this rectangle check.
local RUNWAY_HEADING_DEG = 67

-- Use a generous GPS margin to avoid false trigger after a valid runway landing
local GPS_MARGIN_M = 15

local UPDATE_RATE_MS = 1000

-- Require several consecutive "not flying" checks before judging landing
local NOT_FLYING_CONFIRM_COUNT = 3

local alert_switch = nil
local runway_center = nil

local was_armed = false
local saw_flight = false
local alert_latched = false

local not_flying_count = 0

local last_state = -1
local last_msg = ""

local function status(msg)
    if msg ~= last_msg then
        last_msg = msg
        gcs:send_text(5, "LAND-AWAY: " .. msg)
    end
end

local function warning(msg)
    gcs:send_text(2, "LAND-AWAY WARNING: " .. msg)
end

local function set_state(state, msg)
    if state ~= last_state then
        last_state = state
        status(msg)
    end
end

local function alert_on()
    SRV_Channels:set_output_pwm(ALERT_FUNCTION, ALERT_ON_PWM)
end

local function alert_off()
    SRV_Channels:set_output_pwm(ALERT_FUNCTION, ALERT_OFF_PWM)
end

local function deg_to_rad(deg)
    return deg * math.pi / 180.0
end

local function get_runway_center()
    if runway_center == nil then
        runway_center = Location()
        runway_center:lat(RUNWAY_CENTER_LAT_E7)
        runway_center:lng(RUNWAY_CENTER_LON_E7)
        runway_center:alt(0)
    end

    return runway_center
end

local function inside_runway_rectangle(pos_now, center)
    local distance = center:get_distance(pos_now)
    local bearing = center:get_bearing(pos_now)

    if distance == nil or bearing == nil then
        return false, 0, 0
    end

    -- ArduPilot bearing is in centidegrees
    local bearing_deg = bearing / 100.0

    -- Convert aircraft position into runway-aligned coordinates
    local angle_diff_deg = bearing_deg - RUNWAY_HEADING_DEG
    local angle_rad = deg_to_rad(angle_diff_deg)

    local along_runway_m = distance * math.cos(angle_rad)
    local side_runway_m  = distance * math.sin(angle_rad)

    local max_along_m = (RUNWAY_LENGTH_M / 2.0) + GPS_MARGIN_M
    local max_side_m  = (RUNWAY_WIDTH_M  / 2.0) + GPS_MARGIN_M

    local inside =
        math.abs(along_runway_m) <= max_along_m and
        math.abs(side_runway_m)  <= max_side_m

    return inside, along_runway_m, side_runway_m
end

function update()

    -- Find CH12 aux switch
    if not alert_switch then
        alert_switch = rc:find_channel_for_option(ALERT_SWITCH_OPTION)

        if not alert_switch then
            alert_off()
            warning("No RC switch found. Set RC12_OPTION = 302 and reboot.")
            return update, 1000
        else
            status("RC switch found on option 302")
        end
    end

    local sw_pos = alert_switch:get_aux_switch_pos()
    -- 0 = LOW, 1 = MID, 2 = HIGH

    -- =============================================================
    -- CH12 MID = FORCE OFF + CLEAR AUTO LATCH
    -- =============================================================
    if sw_pos == 1 then
        alert_latched = false
        not_flying_count = 0
        alert_off()
        set_state(1, "CH12 MID: FORCE OFF / LATCH CLEARED")
        return update, UPDATE_RATE_MS
    end

    -- =============================================================
    -- CH12 HIGH = FORCE ON
    -- =============================================================
    if sw_pos == 2 then
        alert_on()
        set_state(2, "CH12 HIGH: FORCE ON")
        return update, UPDATE_RATE_MS
    end

    -- =============================================================
    -- CH12 LOW = AUTO MODE
    -- =============================================================

    -- Once automatically triggered, stay ON until CH12 MID or power removed
    if alert_latched then
        alert_on()
        set_state(3, "AUTO LATCHED: ALERT ON")
        return update, UPDATE_RATE_MS
    end

    local armed = arming:is_armed()
    local flying = vehicle:get_likely_flying()

    if armed then
        was_armed = true
    end

    if flying then
        saw_flight = true
        not_flying_count = 0
        alert_off()
        set_state(10, "AUTO: flight detected, alert OFF")
        return update, UPDATE_RATE_MS
    end

    -- Before the aircraft has actually flown, keep alert OFF
    if not was_armed or not saw_flight then
        alert_off()
        set_state(11, "AUTO: before flight, alert OFF")
        return update, UPDATE_RATE_MS
    end

    -- Confirm not-flying for a few seconds before judging landed position
    not_flying_count = not_flying_count + 1

    if not_flying_count < NOT_FLYING_CONFIRM_COUNT then
        alert_off()
        set_state(14, "AUTO: possible landing, confirming...")
        return update, UPDATE_RATE_MS
    end

    local pos_now = ahrs:get_position()
    local center = get_runway_center()

    -- After confirmed flight, if GPS unavailable, fail safe to alert ON
    if pos_now == nil or center == nil then
        alert_latched = true
        alert_on()
        set_state(13, "AUTO: after flight but no GPS - ALERT ON")
        return update, UPDATE_RATE_MS
    end

    local inside, along_m, side_m = inside_runway_rectangle(pos_now, center)

    if inside then
        alert_off()
        set_state(20, string.format(
            "AUTO: landed on runway, along %.1fm, side %.1fm",
            along_m,
            side_m
        ))
    else
        alert_latched = true
        alert_on()
        set_state(21, string.format(
            "AUTO: LANDED AWAY, along %.1fm, side %.1fm - ALERT ON",
            along_m,
            side_m
        ))
    end

    return update, UPDATE_RATE_MS
end

alert_off()
status("Loaded - CH12 LOW=AUTO, MID=OFF/CLEAR, HIGH=ON")
status("BMFA runway: 280m x 40m, heading 067 true")

return update, UPDATE_RATE_MS