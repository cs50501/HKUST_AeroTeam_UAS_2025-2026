-- =============================================================
-- CIRCULAR WAYPOINT NAVIGATION SYSTEM FOR ARDUPLANE
-- UAS Challenge 2026
-- =============================================================
--
-- WHAT THIS SCRIPT DOES:
--
--   1. Reads an existing mission already loaded in Mission Planner.
--
--   2. Replaces each normal NAV_WAYPOINT with 3 outside-arc
--      waypoints, so the aircraft flies around the outside of the
--      turn corner instead of directly through the organiser waypoint.
--
--   3. Keeps TAKEOFF, LAND, payload points, DO commands, servo commands,
--      speed commands, etc. unchanged unless specifically handled.
--
--   4. Detects the final landing approach geometry using two alignment
--      reference waypoints placed around the LAND item.
--
--   5. Removes the two alignment reference waypoints from the final
--      mission and inserts:
--
--          pre-approach waypoint
--          final-approach waypoint
--          LAND
--
--      This gives ArduPlane a safer, more realistic autoland approach.
--
-- IMPORTANT:
--
--   This script modifies the mission stored on the flight controller.
--   Always save your original Mission Planner mission file first.
--
--   Use SITL / bench verification first.
--   After this script runs, click "Download" in Mission Planner and
--   visually check every waypoint before flying.
--
-- =============================================================
--
-- REQUIRED MISSION STRUCTURE IN MISSION PLANNER BEFORE SCRIPT RUNS:
--
--   0:   HOME                    automatic
--   1:   TAKEOFF                 kept unchanged
--   2:   Nav WP1                 arc generated
--   3:   Nav WP2                 arc generated
--   ...
--   X:   P1                      add to SKIP_ARC_INDICES
--   X+1: P2                      add to SKIP_ARC_INDICES
--   X+2: P3                      add to SKIP_ARC_INDICES
--   ...
--   N-3: Alignment 1             NAV_WAYPOINT, geometry reference only
--   N-2: LAND                    NAV_LAND, actual touchdown / TOAL point
--   N-1: Alignment 2             NAV_WAYPOINT, geometry reference only
--
-- Alignment 1 and Alignment 2 are NOT flown.
-- They are only used to calculate the landing approach direction.
--
-- The script produces:
--
--   ... last expanded navigation waypoint ...
--   pre-approach waypoint
--   final-approach waypoint
--   LAND
--
-- =============================================================

gcs:send_text(0, "CIRC WP: script loaded")

-- =============================================================
-- CONFIGURATION — EDIT THESE AFTER RECEIVING COMPETITION WAYPOINTS
-- =============================================================

-- 0-indexed original mission item numbers that should NOT have arcs generated.
-- Add your payload release points here, e.g. P1, P2, P3.
--
-- Example:
--   If Mission Planner shows:
--      9  = P1
--      10 = P2
--      11 = P3
--   then keep:
--      local SKIP_ARC_INDICES = {9, 10, 11}
--
-- Do NOT include Alignment 1 or Alignment 2 here.
-- They are removed automatically.
local SKIP_ARC_INDICES = {9, 10, 11}

-- Arc radius around each organiser waypoint.
--
-- 60 m is a safer starting value for fixed-wing at roughly 15–20 m/s.
-- If this pushes you too close to the geofence, reduce only after SITL
-- and flight-test evidence.
local CIRCLE_RADIUS = 60.0

-- Number of generated points per corner.
-- 3 points gives entry / middle / exit.
local NUM_CIRCLE_POINTS = 3

-- Normal generated waypoint acceptance radius.
--
-- IMPORTANT:
-- This is written to MAV_CMD_NAV_WAYPOINT param2, not param1.
local ACCEPTANCE_RADIUS = 15.0

-- If the turn angle is smaller than this, the script will not generate
-- an arc because there is basically no meaningful corner to go around.
local MIN_TURN_ANGLE_DEG = 5.0

-- Landing approach setup.
--
-- Two waypoints are inserted before LAND, both within 150m total.
--
--   Pre-approach:   150m before LAND — lines the aircraft up on the
--                   correct heading at a safe altitude before descent.
--   Final approach: 75m before LAND  — commits the aircraft to the
--                   final descent into the 20x20m TOAL box.
--
-- Glide slope from final approach to LAND:
--   altitude drop = PRE_APPROACH_ALT_M - FINAL_APPROACH_ALT_M
--   over distance = PRE_APPROACH_DISTANCE_M - FINAL_APPROACH_DISTANCE_M
--   slope         = (alt drop) / distance
--
-- At these values: (15 - 8) / (150 - 75) = 7/75 = 9.3%
-- This is within typical autoland limits.
--
-- You MUST verify both waypoints remain inside the geofence after
-- downloading the expanded mission in Mission Planner.
local PRE_APPROACH_DISTANCE_M   = 150.0
local PRE_APPROACH_ALT_M        = 15.0
local PRE_APPROACH_ACCEPT_M     = 25.0

local FINAL_APPROACH_DISTANCE_M = 75.0
local FINAL_APPROACH_ALT_M      = 8.0
local FINAL_APPROACH_ACCEPT_M   = 20.0

-- Maximum mission items to read.
-- Set this higher than your expected original mission length.
local MAX_MISSION_ITEMS = 120

-- If true, the script only prints what it would do and does NOT modify mission.
-- For actual mission generation, keep false.
local DRY_RUN = false

-- =============================================================
-- MAVLink command constants
-- =============================================================

local CMD_NAV_WAYPOINT = 16
local CMD_NAV_LAND     = 21
local CMD_NAV_TAKEOFF  = 22

-- =============================================================
-- STATE
-- =============================================================

local mission_initialized = false

-- =============================================================
-- LOGGING HELPERS
-- =============================================================

local function info(msg)
    gcs:send_text(5, "CIRC WP: " .. msg)
end

local function debug_msg(msg)
    gcs:send_text(6, "CIRC WP: " .. msg)
end

local function warning(msg)
    gcs:send_text(2, "CIRC WP WARNING: " .. msg)
end

local function alert(msg)
    gcs:send_text(0, "CIRC WP: " .. msg)
end

-- =============================================================
-- SAFETY HELPERS
-- =============================================================

local function vehicle_is_armed()
    local ok, result = pcall(function()
        return arming:is_armed()
    end)

    if ok and result == true then
        return true
    end

    return false
end

local function mission_is_running()
    -- AP_Mission state is normally:
    -- 0 = stopped
    -- 1 = running
    -- 2 = complete
    --
    -- We only block definitely-running missions.
    local ok, result = pcall(function()
        return mission:state()
    end)

    if ok and type(result) == "number" and result == 1 then
        return true
    end

    return false
end

local function safe_clear_mission()
    local ok, result = pcall(function()
        return mission:clear()
    end)

    if not ok then
        warning("mission:clear() error: " .. tostring(result))
        return false
    end

    -- Some firmware versions may return nil on success.
    -- Only treat explicit false as failure.
    if result == false then
        warning("mission:clear() returned false")
        return false
    end

    return true
end

local function safe_set_item(index, item)
    local ok, result = pcall(function()
        return mission:set_item(index, item)
    end)

    if not ok then
        warning("mission:set_item(" .. tostring(index) .. ") error: " .. tostring(result))
        return false
    end

    if result == false then
        warning("mission:set_item(" .. tostring(index) .. ") returned false")
        return false
    end

    return true
end

-- =============================================================
-- SKIP SET
-- =============================================================

local skip_set = {}

for _, idx in ipairs(SKIP_ARC_INDICES) do
    skip_set[idx] = true
end

local function should_skip_arc(index)
    return skip_set[index] == true
end

-- =============================================================
-- MATH HELPERS
-- =============================================================

local function deg2rad(d)
    return d * math.pi / 180.0
end

local function rad2deg(r)
    return r * 180.0 / math.pi
end

local function wrap360(deg)
    deg = deg % 360.0
    if deg < 0 then
        deg = deg + 360.0
    end
    return deg
end

-- Returns signed angle in (-180, 180].
--
-- With compass bearings:
--   positive = clockwise turn = right turn
--   negative = counter-clockwise turn = left turn
local function wrap180(deg)
    deg = deg % 360.0
    if deg > 180.0 then
        deg = deg - 360.0
    end
    return deg
end

-- =============================================================
-- MISSION ITEM HELPERS
-- =============================================================

local function pcall_get(method_func, default_value)
    local ok, result = pcall(method_func)
    if ok then
        return result
    end
    return default_value
end

local function pcall_set(method_func)
    pcall(method_func)
end

-- Generic clone of a mission item.
-- This is safer than reusing the original userdata after mission:clear().
local function clone_mission_item(src_item, new_seq)
    if not src_item then
        return nil
    end

    local item = mission:get_item(0)
    if not item then
        warning("cannot read HOME as mission item template")
        return nil
    end

    item:seq(new_seq)
    item:command(src_item:command())
    item:frame(src_item:frame())

    item:param1(src_item:param1())
    item:param2(src_item:param2())
    item:param3(src_item:param3())
    item:param4(src_item:param4())

    item:x(src_item:x())
    item:y(src_item:y())
    item:z(src_item:z())

    -- These methods may not exist on every firmware build, so use pcall.
    local current_val = pcall_get(function()
        return src_item:current()
    end, 0)

    local autocontinue_val = pcall_get(function()
        return src_item:autocontinue()
    end, 1)

    pcall_set(function()
        item:current(current_val)
    end)

    pcall_set(function()
        item:autocontinue(autocontinue_val)
    end)

    return item
end

-- =============================================================
-- LOCATION HELPERS
-- =============================================================

local function item_to_location(item)
    if not item then
        return nil
    end

    local lat_int = item:x()
    local lng_int = item:y()

    -- No usable lat/lng.
    if lat_int == 0 and lng_int == 0 then
        return nil
    end

    local loc = Location()
    loc:lat(lat_int)
    loc:lng(lng_int)

    -- Mission item z is metres. Location alt is centimetres.
    loc:alt(math.floor(item:z() * 100.0 + 0.5))
    loc:relative_alt(true)

    return loc
end

local function clone_location(base_loc, north_m, east_m)
    if not base_loc then
        return nil
    end

    local loc = Location()
    loc:lat(base_loc:lat())
    loc:lng(base_loc:lng())
    loc:alt(base_loc:alt())
    loc:relative_alt(true)

    if (north_m and north_m ~= 0) or (east_m and east_m ~= 0) then
        loc:offset(north_m or 0, east_m or 0)
    end

    return loc
end

local function set_location_alt_m(loc, alt_m)
    if not loc then
        return
    end

    loc:alt(math.floor(alt_m * 100.0 + 0.5))
    loc:relative_alt(true)
end

local function bearing_deg(loc_a, loc_b)
    return wrap360(rad2deg(loc_a:get_bearing(loc_b)))
end

-- =============================================================
-- READ MISSION
-- =============================================================

local function get_mission_count()
    local ok, result = pcall(function()
        return mission:num_commands()
    end)

    if ok and type(result) == "number" and result > 0 then
        return math.min(result, MAX_MISSION_ITEMS)
    end

    -- Fallback method.
    local count = 0
    for i = 0, MAX_MISSION_ITEMS - 1 do
        local item = mission:get_item(i)
        if not item then
            break
        end
        count = i + 1
    end

    return count
end

local function read_existing_mission()
    local total = get_mission_count()

    if total <= 0 then
        return nil, 0
    end

    local items = {}

    for i = 0, total - 1 do
        local item = mission:get_item(i)
        if not item then
            warning("missing mission item at index " .. tostring(i))
            return nil, 0
        end

        items[i] = item
    end

    return items, total
end

-- =============================================================
-- LANDING APPROACH DETECTION
--
-- Required original mission ending:
--
--   total-3: Alignment 1   NAV_WAYPOINT
--   total-2: LAND          NAV_LAND
--   total-1: Alignment 2   NAV_WAYPOINT
--
-- Alignment points define the approach line.
--
-- Generated (all within 150m of LAND):
--
--   pre-approach   150m before LAND, 15m AGL
--   final-approach  75m before LAND,  8m AGL
--   LAND
-- =============================================================

local function make_approach_point(land_loc, approach_bearing_deg, distance_before_land_m, alt_m)
    local rad = deg2rad(approach_bearing_deg)

    -- "Before LAND" means offset opposite the approach direction.
    local north_off = -distance_before_land_m * math.cos(rad)
    local east_off  = -distance_before_land_m * math.sin(rad)

    local loc = clone_location(land_loc, north_off, east_off)
    set_location_alt_m(loc, alt_m)

    return loc
end

local function detect_landing_approach(items, total)
    if total < 4 then
        warning("mission too short to detect landing approach")
        return nil
    end

    local align1_idx = total - 3
    local land_idx   = total - 2
    local align2_idx = total - 1

    local align1_item = items[align1_idx]
    local land_item   = items[land_idx]
    local align2_item = items[align2_idx]

    if not align1_item or not land_item or not align2_item then
        warning("missing final alignment / LAND items")
        return nil
    end

    if align1_item:command() ~= CMD_NAV_WAYPOINT then
        warning("expected Alignment 1 NAV_WAYPOINT at index " ..
            tostring(align1_idx) .. ", got command " .. tostring(align1_item:command()))
        return nil
    end

    if land_item:command() ~= CMD_NAV_LAND then
        warning("expected LAND at index " ..
            tostring(land_idx) .. ", got command " .. tostring(land_item:command()))
        return nil
    end

    if align2_item:command() ~= CMD_NAV_WAYPOINT then
        warning("expected Alignment 2 NAV_WAYPOINT at index " ..
            tostring(align2_idx) .. ", got command " .. tostring(align2_item:command()))
        return nil
    end

    local align1_loc = item_to_location(align1_item)
    local align2_loc = item_to_location(align2_item)
    local land_loc   = item_to_location(land_item)

    if not align1_loc or not align2_loc then
        warning("alignment waypoints have invalid lat/lng")
        return nil
    end

    if not land_loc then
        warning("LAND item has invalid lat/lng. Set LAND position explicitly in Mission Planner.")
        return nil
    end

    local approach_bearing = bearing_deg(align1_loc, align2_loc)

    local pre_loc = make_approach_point(
        land_loc,
        approach_bearing,
        PRE_APPROACH_DISTANCE_M,
        PRE_APPROACH_ALT_M
    )

    local final_loc = make_approach_point(
        land_loc,
        approach_bearing,
        FINAL_APPROACH_DISTANCE_M,
        FINAL_APPROACH_ALT_M
    )

    if not pre_loc or not final_loc then
        warning("failed to generate approach waypoints")
        return nil
    end

    info(string.format(
        "approach bearing %.1f deg | pre %.0fm/%.1fm AGL | final %.0fm/%.1fm AGL",
        approach_bearing,
        PRE_APPROACH_DISTANCE_M,
        PRE_APPROACH_ALT_M,
        FINAL_APPROACH_DISTANCE_M,
        FINAL_APPROACH_ALT_M
    ))

    return {
        align1_idx = align1_idx,
        land_idx   = land_idx,
        align2_idx = align2_idx,

        land_item  = land_item,

        approach_bearing = approach_bearing,

        approach_points = {
            {
                name       = "pre-approach",
                loc        = pre_loc,
                acceptance = PRE_APPROACH_ACCEPT_M
            },
            {
                name       = "final-approach",
                loc        = final_loc,
                acceptance = FINAL_APPROACH_ACCEPT_M
            }
        },

        -- Used for arc geometry of the last navigation waypoint before landing.
        -- The last arc's outgoing bearing will orient toward the approach line.
        first_approach_loc = pre_loc
    }
end

-- =============================================================
-- ADJACENT LOCATION SEARCH FOR ARC GEOMETRY
-- =============================================================

local function find_prev_location(start_idx, items, remove_set)
    for i = start_idx - 1, 0, -1 do
        if items[i] and not remove_set[i] then
            local loc = item_to_location(items[i])
            if loc then
                return loc
            end
        end
    end

    return nil
end

local function find_next_location(start_idx, items, total, remove_set, approach)
    for i = start_idx + 1, total - 1 do
        if not remove_set[i] then
            -- If the next real navigable item is LAND, use the generated
            -- pre-approach location as the geometry target instead.
            -- The aircraft will fly to the approach points before LAND,
            -- not directly to LAND from the last nav waypoint.
            if approach and i == approach.land_idx then
                return approach.first_approach_loc
            end

            if items[i] then
                local loc = item_to_location(items[i])
                if loc then
                    return loc
                end
            end
        end
    end

    return nil
end

-- =============================================================
-- ARC GENERATION
--
-- Rule T2.8.2:
--   "In a turn to the right, the air vehicle must pass the
--    waypoint to the left."
--
--   RIGHT turn (+): outside = LEFT side  → arc offset = -90°
--   LEFT  turn (-): outside = RIGHT side → arc offset = +90°
--
-- Bearing convention:
--   0 deg = north, 90 deg = east, positive = clockwise
-- =============================================================

local function generate_arc_points(center_item, prev_loc, next_loc)
    local center_loc = item_to_location(center_item)

    if not center_loc or not prev_loc or not next_loc then
        return nil, "missing geometry location"
    end

    local bearing_in  = bearing_deg(prev_loc, center_loc)
    local bearing_out = bearing_deg(center_loc, next_loc)

    local turn = wrap180(bearing_out - bearing_in)

    if math.abs(turn) < MIN_TURN_ANGLE_DEG then
        return nil, "near-collinear"
    end

    local side_offset
    local sweep_sign
    local sweep_magnitude

    if turn > 0 then
        -- Right turn: waypoint must remain on aircraft left side (outside).
        side_offset     = -90.0
        sweep_sign      = 1.0
        sweep_magnitude = turn
    else
        -- Left turn: waypoint must remain on aircraft right side (outside).
        side_offset     = 90.0
        sweep_sign      = -1.0
        sweep_magnitude = -turn
    end

    local arc_start = wrap360(bearing_in + side_offset)

    debug_msg(string.format(
        "arc: bin=%.1f bout=%.1f turn=%.1f side=%.0f sweep=%.1f start=%.1f",
        bearing_in,
        bearing_out,
        turn,
        side_offset,
        sweep_magnitude,
        arc_start
    ))

    local points = {}

    for i = 1, NUM_CIRCLE_POINTS do
        local frac = 0.0

        if NUM_CIRCLE_POINTS > 1 then
            frac = (i - 1) / (NUM_CIRCLE_POINTS - 1)
        else
            frac = 0.5
        end

        local angle_deg = wrap360(arc_start + sweep_sign * frac * sweep_magnitude)
        local angle_rad = deg2rad(angle_deg)

        local north_off = CIRCLE_RADIUS * math.cos(angle_rad)
        local east_off  = CIRCLE_RADIUS * math.sin(angle_rad)

        local pt = clone_location(center_loc, north_off, east_off)

        if pt then
            table.insert(points, pt)
        end
    end

    if #points == 0 then
        return nil, "no points generated"
    end

    return points, "ok"
end

-- =============================================================
-- BUILD GENERATED NAV WAYPOINT
-- =============================================================

local function build_nav_waypoint(seq, loc, acceptance_radius)
    if not loc then
        return nil
    end

    local item = mission:get_item(0)
    if not item then
        warning("cannot read HOME as waypoint template")
        return nil
    end

    item:seq(seq)

    pcall_set(function()
        item:current(0)
    end)

    pcall_set(function()
        item:autocontinue(1)
    end)

    item:command(CMD_NAV_WAYPOINT)
    item:frame(3)   -- MAV_FRAME_GLOBAL_RELATIVE_ALT

    -- MAV_CMD_NAV_WAYPOINT:
    -- param1 = hold time
    -- param2 = acceptance radius
    -- param3 = pass radius
    -- param4 = yaw
    item:param1(0)
    item:param2(acceptance_radius or ACCEPTANCE_RADIUS)
    item:param3(0)
    item:param4(0)

    item:x(loc:lat())
    item:y(loc:lng())
    item:z(loc:alt() / 100.0)

    return item
end

-- =============================================================
-- BUILD EXPANDED MISSION
-- =============================================================

local function build_expanded_mission(raw_items, total, approach)
    local new_items = {}
    local new_count = 0

    local remove_set = {
        [approach.align1_idx] = true,
        [approach.align2_idx] = true
    }

    for i = 0, total - 1 do
        local item = raw_items[i]

        if item then
            if remove_set[i] then
                debug_msg("item " .. tostring(i) .. " removed: landing alignment reference")

            elseif i == approach.land_idx then
                -- Insert generated approach waypoints before LAND.
                for _, ap in ipairs(approach.approach_points) do
                    local ap_item = build_nav_waypoint(new_count, ap.loc, ap.acceptance)

                    if not ap_item then
                        warning("failed to build " .. ap.name .. " waypoint")
                        return nil, 0
                    end

                    new_items[new_count] = ap_item
                    info(ap.name .. " inserted at index " .. tostring(new_count))
                    new_count = new_count + 1
                end

                -- Clone LAND item and resequence.
                local land_clone = clone_mission_item(item, new_count)

                if not land_clone then
                    warning("failed to clone LAND item")
                    return nil, 0
                end

                new_items[new_count] = land_clone
                info("LAND inserted at index " .. tostring(new_count))
                new_count = new_count + 1

            else
                local cmd = item:command()

                local is_home    = (i == 0)
                local is_takeoff = (cmd == CMD_NAV_TAKEOFF)
                local is_nav_wp  = (cmd == CMD_NAV_WAYPOINT)
                local is_skipped = should_skip_arc(i)

                if is_home or is_takeoff or not is_nav_wp or is_skipped then
                    -- Copy unchanged, resequenced.
                    local clone = clone_mission_item(item, new_count)

                    if not clone then
                        warning("failed to clone original item " .. tostring(i))
                        return nil, 0
                    end

                    new_items[new_count] = clone

                    local why = "copied"
                    if is_home then
                        why = "HOME"
                    elseif is_takeoff then
                        why = "TAKEOFF"
                    elseif is_skipped then
                        why = "skip list"
                    elseif not is_nav_wp then
                        why = "non-NAV command"
                    end

                    debug_msg("item " .. tostring(i) ..
                        " -> index " .. tostring(new_count) ..
                        " (" .. why .. ")")

                    new_count = new_count + 1

                else
                    -- Generate outside arc for this navigation waypoint.
                    local prev_loc = find_prev_location(i, raw_items, remove_set)
                    local next_loc = find_next_location(
                        i, raw_items, total, remove_set, approach)

                    if not prev_loc or not next_loc then
                        warning("WP" .. tostring(i) ..
                            " missing prev/next geometry; copying as-is")

                        local clone = clone_mission_item(item, new_count)

                        if not clone then
                            warning("failed to clone WP" .. tostring(i))
                            return nil, 0
                        end

                        new_items[new_count] = clone
                        new_count = new_count + 1

                    else
                        local arc_pts, reason = generate_arc_points(
                            item, prev_loc, next_loc)

                        if not arc_pts then
                            -- Near-straight: copy original, no arc needed.
                            warning("WP" .. tostring(i) ..
                                " arc skipped (" .. tostring(reason) .. "); copying as-is")

                            local clone = clone_mission_item(item, new_count)

                            if not clone then
                                warning("failed to clone WP" .. tostring(i))
                                return nil, 0
                            end

                            new_items[new_count] = clone
                            new_count = new_count + 1

                        else
                            local first_new = new_count

                            for _, pt in ipairs(arc_pts) do
                                local new_wp = build_nav_waypoint(
                                    new_count, pt, ACCEPTANCE_RADIUS)

                                if not new_wp then
                                    warning("failed to build arc WP for WP" .. tostring(i))
                                    return nil, 0
                                end

                                new_items[new_count] = new_wp
                                new_count = new_count + 1
                            end

                            debug_msg("WP" .. tostring(i) ..
                                " -> " .. tostring(#arc_pts) ..
                                " arc pts at indices " ..
                                tostring(first_new) .. "-" .. tostring(new_count - 1))
                        end
                    end
                end
            end
        end
    end

    return new_items, new_count
end

-- =============================================================
-- UPLOAD EXPANDED MISSION
-- =============================================================

local function upload_expanded_mission(new_items, new_count)
    if DRY_RUN then
        alert("DRY_RUN true: mission NOT modified")
        alert("would upload " .. tostring(new_count) .. " mission items")
        return true
    end

    if not safe_clear_mission() then
        warning("failed to clear existing mission")
        return false
    end

    for i = 0, new_count - 1 do
        local item = new_items[i]

        if not item then
            warning("new_items[" .. tostring(i) .. "] missing")
            mission:clear()
            return false
        end

        if not safe_set_item(i, item) then
            warning("failed writing item " .. tostring(i) ..
                "; mission cleared for safety")
            mission:clear()
            return false
        end
    end

    return true
end

-- =============================================================
-- MAIN PROCESS
-- =============================================================

local function build_and_upload()
    if vehicle_is_armed() then
        warning("vehicle is ARMED — refusing to modify mission")
        return false
    end

    if mission_is_running() then
        warning("mission is RUNNING — refusing to modify mission")
        return false
    end

    local raw_items, total = read_existing_mission()

    if not raw_items or total <= 0 then
        warning("no mission found. Load mission in Mission Planner first.")
        return false
    end

    info("read " .. tostring(total) .. " original mission items")

    local approach = detect_landing_approach(raw_items, total)

    if not approach then
        warning("landing approach detection failed")
        warning("expected final structure: Alignment1, LAND, Alignment2")
        warning("mission was NOT modified")
        return false
    end

    local new_items, new_count = build_expanded_mission(raw_items, total, approach)

    if not new_items or new_count <= 0 then
        warning("failed to build expanded mission")
        return false
    end

    info("built expanded mission: " ..
        tostring(total) .. " original -> " ..
        tostring(new_count) .. " final items")

    if not upload_expanded_mission(new_items, new_count) then
        warning("upload failed")
        return false
    end

    alert("done — " .. tostring(total) ..
        " original -> " .. tostring(new_count) .. " expanded")

    alert("DOWNLOAD mission in Mission Planner and verify before AUTO")
    alert("Check: arcs outside turns, payload points unchanged, approach inside geofence")

    return true
end

-- =============================================================
-- MAIN LOOP
-- =============================================================

function update()
    if not mission_initialized then
        info("processing mission...")

        if build_and_upload() then
            mission_initialized = true
            info("idle — mission already processed this boot")
            return update, 5000
        else
            warning("processing failed; retrying in 3s")
            return update, 3000
        end
    end

    return update, 5000
end

return update, 1000