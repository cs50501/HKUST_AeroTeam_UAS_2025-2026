-- =============================================================
-- CIRCULAR WAYPOINT NAVIGATION SYSTEM FOR ARDUPLANE
-- =============================================================
--
-- OBJECTIVE:
-- This script modifies the standard waypoint-to-waypoint flight behavior
-- to instead generate a circular flight pattern around each original waypoint.
-- 
-- APPROACH:
-- 1. Define 5 dummy mission waypoints (original navigation targets)
-- 2. For each original waypoint, generate 3 new intermediate waypoints
--    arranged in a circular arc (10m radius) around it
-- 3. Insert generated waypoints into the mission between original waypoints
-- 4. The UAV navigates the expanded mission in AUTO mode
--
-- MATHEMATICAL BASIS:
-- - Circle points are generated using parametric equations:
--   * North offset: R * sin(theta) 
--   * East offset:  R * cos(theta)
--   where R = 10m radius, theta varies 0 to 2π
-- 
-- - Geometric continuity is maintained by:
--   * Calculating bearing from WP_N to WP_N+1
--   * Placing first circle point perpendicular to this bearing
--   * Ensuring sequential alignment for smooth transitions
--
-- SOURCE DOCUMENTATION:
-- https://ardupilot.org/plane/docs/common-lua-scripts.html
-- Location methods: get_distance(), offset(), get_bearing()
-- Mission methods: mission:get_item(), mission:set_item()
-- =============================================================

-- =====================================================
-- CONFIGURATION SECTION
-- =====================================================

-- Circle radius in meters (all generated waypoints are this distance from original)
local CIRCLE_RADIUS = 10.0

-- Number of intermediate waypoints to generate per original waypoint
-- (3 creates a smooth 120-degree arc approximation)
local NUM_CIRCLE_POINTS = 3

-- Total original waypoints in the mission (user can define these)
local NUM_ORIGINAL_WAYPOINTS = 5

-- Dummy original mission waypoints
-- Format: {latitude (degrees), longitude (degrees), altitude (meters AGL)}
-- These represent the 5 navigation targets for the mission
-- SOURCE: Location objects in ArduPilot Lua
-- Example coordinates (modify to your actual mission area):
local ORIGINAL_WAYPOINTS = {
    {latitude = 37.7749, longitude = -122.4194, altitude = 100},  -- WP 1: San Francisco area
    {latitude = 37.7850, longitude = -122.4100, altitude = 120},  -- WP 2
    {latitude = 37.7950, longitude = -122.4050, altitude = 110},  -- WP 3
    {latitude = 37.8050, longitude = -122.3950, altitude = 130},  -- WP 4
    {latitude = 37.8150, longitude = -122.3850, altitude = 115},  -- WP 5
}

-- =====================================================
-- GLOBAL STATE
-- =====================================================

local mission_initialized = false
local original_mission_size = 0
local expanded_mission = {}

-- =====================================================
-- UTILITY FUNCTIONS
-- =====================================================

--[[
Function: radians_to_degrees
Convert angle from radians to degrees.
Used because ArduPilot Lua Location methods work in radians but we think in degrees.
--]]
local function radians_to_degrees(rad)
    return rad * 180.0 / math.pi
end

--[[
Function: degrees_to_radians
Convert angle from degrees to radians.
--]]
local function degrees_to_radians(deg)
    return deg * math.pi / 180.0
end

--[[
Function: create_location_from_lat_lon_alt
Creates an ArduPilot Location object from latitude, longitude, and altitude.
Location is a userdata type in ArduPilot Lua representing a geographic coordinate.
SOURCE: ardupilot.org/plane/docs/common-lua-scripts.html (Location section)
--]]
local function create_location_from_lat_lon_alt(lat, lon, alt)
    local loc = Location()
    loc:lat(math.floor(lat * 1e7))      -- latitude in degrees * 1e7 (integer)
    loc:lng(math.floor(lon * 1e7))      -- longitude in degrees * 1e7 (integer)
    loc:alt(math.floor(alt * 100))      -- altitude in meters (stored as cm in Location)
    return loc
end

--[[
Function: generate_circle_points_for_waypoint
Generate 3 intermediate waypoints arranged in a circular arc around a center point.

PARAMETERS:
  center_wp_table: Original waypoint as {latitude, longitude, altitude}
  next_wp_table: Next original waypoint (used for geometric continuity)
  radius: Circle radius in meters

RETURN:
  Array of 3 generated waypoint tables: {latitude, longitude, altitude}

GEOMETRY:
  The 3 points are evenly distributed along a 120-degree arc (360/3).
  To maintain continuity between consecutive original waypoints:
  - Calculate bearing from center to next waypoint
  - Start the circle arc perpendicular to this bearing
  - This aligns the circle naturally with the flight path
  
  Circle parameterization (in NED frame):
  * offset_north = R * sin(theta)
  * offset_east  = R * cos(theta)
  where theta is angle in radians (0 = north, π/2 = east, etc.)

SOURCE:
  Location:offset(offset_north, offset_east) - Translates location by N/E meters
  Location:get_bearing(other_location) - Returns bearing to other location in radians
--]]
local function generate_circle_points_for_waypoint(center_wp_table, next_wp_table, radius)
    -- Create Location objects for the original waypoints
    local center_loc = create_location_from_lat_lon_alt(
        center_wp_table.latitude,
        center_wp_table.longitude,
        center_wp_table.altitude
    )
    
    local next_loc = create_location_from_lat_lon_alt(
        next_wp_table.latitude,
        next_wp_table.longitude,
        next_wp_table.altitude
    )
    
    -- Calculate bearing from current waypoint to next waypoint
    -- This bearing determines the orientation of the circle arc
    -- SOURCE: Location:get_bearing(other_location) returns bearing in radians
    local bearing_to_next = center_loc:get_bearing(next_loc)
    local bearing_degrees = radians_to_degrees(bearing_to_next)
    
    -- Generate 3 points evenly spaced around the circle (120 degrees apart)
    -- Arc starts perpendicular to the bearing to next waypoint
    local circle_points = {}
    
    for i = 1, NUM_CIRCLE_POINTS do
        -- Calculate angle for this circle point (in degrees)
        -- Start at 90 degrees (perpendicular) and increment by 120 degrees
        local angle_offset = (i - 1) * (360 / NUM_CIRCLE_POINTS)
        local circle_angle_deg = bearing_degrees + 90 + angle_offset
        local circle_angle_rad = degrees_to_radians(circle_angle_deg)
        
        -- Calculate north and east offsets using parametric circle equation
        -- offset_north = R * sin(theta)
        -- offset_east = R * cos(theta)
        local offset_north = radius * math.sin(circle_angle_rad)
        local offset_east = radius * math.cos(circle_angle_rad)
        
        -- Create a copy of the center location and apply the offset
        -- SOURCE: Location:offset(offset_north, offset_east) modifies in-place
        local circle_loc = create_location_from_lat_lon_alt(
            center_wp_table.latitude,
            center_wp_table.longitude,
            center_wp_table.altitude
        )
        circle_loc:offset(offset_north, offset_east)
        
        -- Extract lat/lon from Location (stored as integers * 1e7 and cm)
        local circle_lat = circle_loc:lat() / 1e7
        local circle_lon = circle_loc:lng() / 1e7
        local circle_alt = circle_loc:alt() / 100  -- Convert cm back to meters
        
        -- Store the generated circle point
        table.insert(circle_points, {
            latitude = circle_lat,
            longitude = circle_lon,
            altitude = circle_alt
        })
    end
    
    return circle_points
end

--[[
Function: waypoint_table_to_mavlink_mission_item
Convert a simple waypoint table {lat, lon, alt} into a MAVLink mission item format.

This is necessary because ArduPilot mission:set_item() requires mavlink_mission_item_int_t format.

MAVLink mission item fields (simplified):
  command: MAV_CMD_NAV_WAYPOINT = 16 (standard navigate-to-waypoint command)
  frame: MAV_FRAME_GLOBAL_RELATIVE_ALT = 3 (altitude relative to home)
  x: latitude in degrees * 1e7 (as integer)
  y: longitude in degrees * 1e7 (as integer)
  z: altitude in meters above home
  autocontinue: 1 (automatically proceed to next command)

SOURCE:
  mission:set_item() documentation in ardupilot.org/plane/docs/common-lua-scripts.html
  MAVLink mission command format
--]]
local function waypoint_table_to_mavlink_mission_item(wp_table)
    local item = {}
    
    -- MAV_CMD_NAV_WAYPOINT = 16 (fly to waypoint)
    -- SOURCE: MAVLink protocol (common.xml)
    item.command = 16
    
    -- MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
    -- (Latitude/Longitude in WGS84, altitude relative to home)
    -- SOURCE: MAVLink protocol
    item.frame = 3
    
    -- Latitude in degrees * 1e7 (stored as integer)
    item.x = math.floor(wp_table.latitude * 1e7)
    
    -- Longitude in degrees * 1e7 (stored as integer)
    item.y = math.floor(wp_table.longitude * 1e7)
    
    -- Altitude in meters (relative to home)
    item.z = wp_table.altitude
    
    -- Autocontinue flag (1 = automatically proceed to next waypoint)
    item.autocontinue = 1
    
    -- Target system and component (default values)
    item.target_system = 1
    item.target_component = 1
    
    -- Sequence number (set by caller)
    item.seq = 0
    
    return item
end

--[[
Function: build_expanded_mission
Construct the complete mission with original waypoints interspersed with circle points.

MISSION STRUCTURE:
  Mission Item 0: HOME (standard, not modified)
  Mission Item 1-3: Circle points around WP1
  Mission Item 4-6: Circle points around WP2
  ...and so on for all 5 waypoints
  
This creates a total of:
  1 (home) + 5 (original WPs) * 3 (circle points per WP) = 16 mission items

SOURCE:
  Mission is stored in ArduPilot's mission manager
  mission:set_item(index, mavlink_mission_item_int_t) sets waypoint at index
--]]
local function build_expanded_mission()
    expanded_mission = {}
    
    local mission_index = 1  -- Start at 1 (index 0 is HOME)
    
    -- Process each original waypoint
    for wp_idx = 1, NUM_ORIGINAL_WAYPOINTS do
        -- Get current and next waypoint for bearing calculation
        local current_wp = ORIGINAL_WAYPOINTS[wp_idx]
        -- Wrap around to first waypoint if we're at the last one
        local next_wp = ORIGINAL_WAYPOINTS[(wp_idx % NUM_ORIGINAL_WAYPOINTS) + 1]
        
        -- Generate 3 circle points around this waypoint
        local circle_points = generate_circle_points_for_waypoint(
            current_wp,
            next_wp,
            CIRCLE_RADIUS
        )
        
        -- Insert each circle point into the mission
        for _, circle_point in ipairs(circle_points) do
            local mavlink_item = waypoint_table_to_mavlink_mission_item(circle_point)
            mavlink_item.seq = mission_index
            table.insert(expanded_mission, mavlink_item)
            mission_index = mission_index + 1
        end
    end
    
    gcs:send_text(5, "Circular mission generated: " .. mission_index - 1 .. " waypoints")
    return expanded_mission
end

--[[
Function: upload_mission_to_autopilot
Write the generated mission into the autopilot's mission storage.

This function iterates through the expanded mission and uses mission:set_item()
to upload each waypoint to the flight controller.

SOURCE:
  mission:set_item(index, mavlink_mission_item_int_t)
  https://ardupilot.org/plane/docs/common-lua-scripts.html
--]]
local function upload_mission_to_autopilot(mission_data)
    local success_count = 0
    
    for idx, item in ipairs(mission_data) do
        -- mission:set_item() expects index starting at 1 (0 is HOME)
        if mission:set_item(idx, item) then
            success_count = success_count + 1
        else
            gcs:send_text(1, "Failed to set waypoint " .. idx)  -- Severity 1 = ALERT
            return false
        end
    end
    
    gcs:send_text(5, "Uploaded " .. success_count .. " waypoints to autopilot")
    return true
end

-- =====================================================
-- MAIN INITIALIZATION AND UPDATE LOOP
-- =====================================================

--[[
Function: update
Main periodic update function called by the ArduPilot scheduler.

This function runs approximately every 100ms in the background.
On first run, it generates and uploads the circular mission.
On subsequent runs, it monitors the mission progress.

SOURCE:
  Return pattern: return update, 100
  (reschedule this function in 100ms)
  https://ardupilot.org/plane/docs/common-lua-scripts.html
--]]
function update()
    -- Only initialize once
    if not mission_initialized then
        gcs:send_text(5, "Initializing circular waypoint mission...")
        
        -- Generate the expanded mission with circle points
        build_expanded_mission()
        
        -- Upload mission to autopilot
        if upload_mission_to_autopilot(expanded_mission) then
            mission_initialized = true
            gcs:send_text(5, "Circular mission ready! Switch to AUTO mode to fly")
        else
            gcs:send_text(1, "Mission upload failed")
        end
    end
    
    -- Optional: Monitor mission progress
    -- Uncomment the lines below to log current waypoint index
    --[[
    local current_wp = mission:get_current_nav_index()
    if current_wp and current_wp > 0 then
        gcs:send_text(6, "Current WP: " .. current_wp)
    end
    --]]
    
    return update, 100  -- Reschedule in 100ms
end

-- =====================================================
-- SCRIPT ENTRY POINT
-- =====================================================
-- Return the update function and initial delay (in milliseconds)
-- SOURCE: ardupilot.org/plane/docs/common-lua-scripts.html
return update, 100
