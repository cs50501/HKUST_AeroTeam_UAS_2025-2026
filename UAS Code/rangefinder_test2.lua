local UPDATE_RATE_MS = 1000

local function status(msg)
    gcs:send_text(5, "RF TEST: " .. msg)
end

function update()
    local ok1, count = pcall(function()
        return rangefinder:num_sensors()
    end)
    status("num_sensors: " .. tostring(ok1) .. " / " .. tostring(count))

    local ok2, hasdata = pcall(function()
        return rangefinder:has_data_orient(25)
    end)
    status("has_data: " .. tostring(ok2) .. " / " .. tostring(hasdata))

    local ok3, dist = pcall(function()
        return rangefinder:distance_orient(25)
    end)
    status("distance_m: " .. tostring(ok3) .. " / " .. tostring(dist))

    return update, UPDATE_RATE_MS
end

status("RANGEFINDER FUNCTION TEST LOADED")
return update, UPDATE_RATE_MS