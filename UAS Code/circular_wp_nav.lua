-- =============================================================
-- CIRCULAR WAYPOINT NAVIGATION SYSTEM FOR ARDUPLANE
-- =============================================================
--
-- OBJECTIVE:
-- For each original waypoint, generate 3 intermediate waypoints
-- arranged in a clockwise arc of radius CIRCLE_RADIUS around it.
-- The arc begins -90° from the incoming bearing and ends -90°
-- from the outgoing bearing, keeping the arc on the RIGHT side
-- of the flight path.
--
-- MATHEMATICAL BASIS:
--
--   Arc start angle  = bearing_in  - 90°   (right of incoming direction)
--   Arc end angle    = bearing_out - 90°   (right of outgoing direction)
--   Sweep clockwise from start to end.
--   3 equally-spaced points are placed along this arc.
--
--   Circle center = the original waypoint itself.
--   Point offset from center:
--     north = R * cos(angle_from_north_rad)
--     east  = R * sin(angle_from_north_rad)
--   (compass convention: 0° = north, 90° = east)
--
-- WORKED EXAMPLE (matches your test case):
--   home=(0,0), wp1=(1,0), wp2=(1,1), wp3=(0,1), wp4=(0,0)
--   At wp1:
--     incoming bearing home→wp1 = 90° (east)
--     outgoing bearing wp1→wp2  = 0°  (north)
--     arc start angle  = 90  - 90 = 0°   → pt = (0°N) = north = (1,-10) ← south in 2D but
--                                                                   north offset negative
--     Wait — see note below on coordinate conventions.
--
--   In standard NED (north = +y on paper), your example uses:
--     wp1=(1,0), home=(0,0) → incoming direction is +x (east), bearing_in=90°
--     wp2=(1,1)             → outgoing direction is +y (north), bearing_out=0°
--     arc start = 90-90=0° → north offset=R, east offset=0 → gen1=(1,-10) ✓
--     arc end   = 0-90=-90°= 270° → north offset=0, east offset=-R... 
--
--   Hmm — the example has gen3=(11,0) which is east of wp1=(1,0) by 10 units,
--   so arc end is EAST (90°), not west. The convention in the example is that
--   "north" = +y and "east" = +x, and:
--     gen1=(1,-10): east=0, south=10  → bearing from wp1 = 180° (south)
--     gen3=(11,0):  east=10, north=0  → bearing from wp1 = 90°  (east)
--   So arc goes from south (180°) to east (90°)... that is COUNTER-clockwise.
--
--   Re-examining: the incoming direction is EAST (+x). Right-perpendicular
--   of east in standard 2D = south = -y → gen1=(1,-10) ✓
--   The outgoing direction is NORTH (+y). Right-perpendicular of north = east = +x
--   → gen3=(1+10,0)=(11,0) ✓
--   gen2 is at 45° between south and east = southeast:
--     (1 + 10*sin(45°), 0 - 10*cos(45°)) — no wait...
--     southeast from wp1=(1,0): +x and -y: (1+7.07, 0-7.07)=(8.07,-7.07) ✓
--
--   So the arc goes: south → southeast → east, which is CLOCKWISE in standard
--   math axes (where +y is up). In NED frame (where +y is down/south), this is
--   counter-clockwise — but ArduPilot uses NED so we handle the sign carefully.
--
-- COORDINATE SYSTEM IN THIS SCRIPT:
--   ArduPilot bearings: 0° = north, 90° = east, clockwise positive.
--   Right-perpendicular of a bearing B = B + 90° (clockwise turn).
--   Point at angle A from a center (compass bearing):
--     north_offset = R * cos(A_rad)
--     east_offset  = R * sin(A_rad)
--
-- WAYPOINT RADIUS NOTE:
--   WPNAV_RADIUS / acceptance radius of exactly 0 is not recommended for
--   fixed-wing aircraft — the autopilot may oscillate trying to hit a point
--   with zero tolerance. A value of 2–5m gives clean passes without overshoot.
--   Set via param1 of MAV_CMD_NAV_WAYPOINT.
--
-- SOURCE DOCUMENTATION:
--   https://ardupilot.org/plane/docs/common-lua-scripts.html
--   https://ardupilot.org/plane/docs/common-rcoutput-mapping.html
-- =============================================================

-- =====================================================
-- CONFIGURATION — EDIT THESE
-- =====================================================

local CIRCLE_RADIUS     = 10.0   -- metres, arc radius around each waypoint
local NUM_CIRCLE_POINTS = 3      -- waypoints generated per original waypoint
local ACCEPTANCE_RADIUS = 3.0    -- metres; small but nonzero (param1 of NAV_WAYPOINT)

-- 4 original mission waypoints {lat degrees, lon degrees, alt metres AGL}
-- REPLACE with your actual coordinates before flying.
local ORIGINAL_WAYPOINTS = {
    {latitude = 37.7749, longitude = -122.4194, altitude = 100},  -- WP 1
    {latitude = 37.7850, longitude = -122.4100, altitude = 120},  -- WP 2
    {latitude = 37.7950, longitude = -122.4050, altitude = 110},  -- WP 3
    {latitude = 37.8050, longitude = -122.3950, altitude = 130},  -- WP 4
}

local NUM_ORIGINAL_WAYPOINTS = #ORIGINAL_WAYPOINTS

-- =====================================================
-- STATE
-- =====================================================

local mission_initialized = false

-- =====================================================
-- MATH HELPERS
-- =====================================================

local function deg2rad(d) return d * math.pi / 180.0 end
local function rad2deg(r) return r * 180.0 / math.pi end

-- Wrap an angle (degrees) into [0, 360)
local function wrap360(deg)
    deg = deg % 360
    if deg < 0 then deg = deg + 360 end
    return deg
end

-- =====================================================
-- LOCATION HELPERS
-- =====================================================

-- Build a Location userdata from degrees / metres-AGL
local function make_location(lat_deg, lon_deg, alt_m)
    local loc = Location()
    loc:lat(math.floor(lat_deg * 1e7 + 0.5))   -- degrees → 1e-7 integer
    loc:lng(math.floor(lon_deg * 1e7 + 0.5))
    loc:alt(math.floor(alt_m  * 100  + 0.5))    -- metres → centimetres
    loc:relative_alt(true)                        -- altitude is AGL / relative
    return loc
end

-- Return bearing IN DEGREES from loc_a to loc_b (0–360, 0 = north)
local function bearing_deg(loc_a, loc_b)
    -- get_bearing() returns radians in ArduPilot Lua
    return wrap360(rad2deg(loc_a:get_bearing(loc_b)))
end

-- =====================================================
-- CORE: generate circle points for one waypoint
--
-- Arc rule:
--   start_angle = bearing_in  + 90°   (right side of incoming leg)
--   end_angle   = bearing_out + 90°   (right side of outgoing leg)
--   sweep clockwise from start to end
--   NUM_CIRCLE_POINTS equally spaced along that arc
-- =====================================================
local function generate_arc_points(center_wp, prev_wp, next_wp)
    local center_loc = make_location(center_wp.latitude,  center_wp.longitude,  center_wp.altitude)
    local prev_loc   = make_location(prev_wp.latitude,    prev_wp.longitude,    prev_wp.altitude)
    local next_loc   = make_location(next_wp.latitude,    next_wp.longitude,    next_wp.altitude)

    -- Incoming bearing: from previous waypoint TO this waypoint
    local bearing_in  = bearing_deg(prev_loc, center_loc)
    -- Outgoing bearing: from this waypoint TO next waypoint
    local bearing_out = bearing_deg(center_loc, next_loc)

    -- Right-perpendicular: turn 90° clockwise
    local arc_start = wrap360(bearing_in  + 90.0)
    local arc_end   = wrap360(bearing_out + 90.0)

    -- Clockwise sweep from arc_start to arc_end.
    -- We always sweep clockwise, so if arc_end <= arc_start we add 360.
    local sweep = arc_end - arc_start
    if sweep <= 0 then sweep = sweep + 360.0 end
    -- Clamp very small sweeps (collinear waypoints) to a full circle
    if sweep < 5.0 then sweep = 360.0 end

    local points = {}
    for i = 1, NUM_CIRCLE_POINTS do
        -- Fraction along the arc: 0 at start, 1 at end
        local frac  = (i - 1) / (NUM_CIRCLE_POINTS - 1)
        -- Guard against NUM_CIRCLE_POINTS == 1
        if NUM_CIRCLE_POINTS == 1 then frac = 0.5 end

        local angle_deg = wrap360(arc_start + frac * sweep)
        local angle_rad = deg2rad(angle_deg)

        -- Compass bearing → NED offsets:
        --   north_offset = R * cos(bearing_rad)
        --   east_offset  = R * sin(bearing_rad)
        local north_off = CIRCLE_RADIUS * math.cos(angle_rad)
        local east_off  = CIRCLE_RADIUS * math.sin(angle_rad)

        -- Clone center and apply offset
        local pt = make_location(center_wp.latitude, center_wp.longitude, center_wp.altitude)
        pt:offset(north_off, east_off)   -- Location:offset(north_m, east_m)

        table.insert(points, pt)
    end

    return points
end

-- =====================================================
-- MISSION ITEM BUILDER
--
-- KEY FIX vs original: we cannot pass a plain Lua table to
-- mission:set_item(). We must get a real mavlink_mission_item_int_t
-- userdata from mission:get_item(), mutate it, then set it back.
--
-- Strategy: read item 0 (HOME) as a template, then overwrite the
-- fields we need. HOME is always present.
-- =====================================================
local function build_nav_waypoint(seq, loc)
    -- Get a real userdata instance to use as our item
    local item = mission:get_item(0)
    if not item then
        gcs:send_text(0, "CIRC WP: cannot read item 0 for template")
        return nil
    end

    -- MAV_CMD_NAV_WAYPOINT = 16
    item:command(16)

    -- MAV_FRAME_GLOBAL_RELATIVE_ALT = 3  (altitude relative to home / AGL)
    item:frame(3)

    -- param1 = acceptance radius (metres).  0 = use WPNAV_RADIUS default.
    -- We use a small nonzero value for tight but achievable passes.
    item:param1(ACCEPTANCE_RADIUS)
    item:param2(0)   -- pass-through radius (0 = stop at WP)
    item:param3(0)   -- loiter time
    item:param4(0)   -- desired yaw (NaN = default)

    -- Latitude / longitude stored as integer degrees × 1e7
    item:x(loc:lat())   -- loc:lat() already returns the int×1e7 value
    item:y(loc:lng())
    -- Altitude in metres (the field is float in mavlink_mission_item_int_t)
    item:z(loc:alt() / 100.0)   -- loc:alt() is in cm; convert to metres

    return item
end

-- =====================================================
-- BUILD AND UPLOAD EXPANDED MISSION
-- =====================================================
local function build_and_upload()
    -- We write starting at index 1 (index 0 = HOME, untouched)
    local wp_index = 1
    local ok = true

    for i = 1, NUM_ORIGINAL_WAYPOINTS do
        -- Wrap indices so last WP connects back to first (closed loop)
        local prev_idx = ((i - 2) % NUM_ORIGINAL_WAYPOINTS) + 1
        local next_idx = (i       % NUM_ORIGINAL_WAYPOINTS) + 1

        local center_wp = ORIGINAL_WAYPOINTS[i]
        local prev_wp   = ORIGINAL_WAYPOINTS[prev_idx]
        local next_wp   = ORIGINAL_WAYPOINTS[next_idx]

        local arc_pts = generate_arc_points(center_wp, prev_wp, next_wp)

        for _, loc in ipairs(arc_pts) do
            local item = build_nav_waypoint(wp_index, loc)
            if not item then
                ok = false
                break
            end

            if not mission:set_item(wp_index, item) then
                gcs:send_text(1, "CIRC WP: set_item failed at index " .. wp_index)
                ok = false
                break
            end

            wp_index = wp_index + 1
        end

        if not ok then break end
    end

    if not ok then return false end

    -- Tell the mission manager how many items we have (HOME + generated)
    -- mission:num_commands() is read-only; ArduPilot auto-detects the count
    -- from the highest index successfully written, so no extra call needed.

    local total = wp_index - 1
    gcs:send_text(5, string.format(
        "CIRC WP: uploaded %d waypoints (%d orig × %d arc pts)",
        total, NUM_ORIGINAL_WAYPOINTS, NUM_CIRCLE_POINTS))
    return true
end

-- =====================================================
-- MAIN LOOP
-- =====================================================
function update()
    if not mission_initialized then
        gcs:send_text(5, "CIRC WP: generating circular mission...")

        if build_and_upload() then
            mission_initialized = true
            gcs:send_text(5, "CIRC WP: ready — switch to AUTO to fly")
        else
            gcs:send_text(1, "CIRC WP: mission upload failed, retrying in 2s")
            return update, 2000   -- retry after 2 s
        end
    end

    return update, 1000   -- idle check every 1 s after init
end

return update, 500   -- first call 500 ms after script load
