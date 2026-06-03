local UPDATE_RATE_MS = 1000

local function status(msg)
    gcs:send_text(5, "RF TEST: " .. msg)
end

function update()

    local ok1, d1 = pcall(function()
        return rangefinder:distance_cm_orient(25)
    end)
    status("distance_cm_orient: " .. tostring(ok1) .. " / " .. tostring(d1))

    local ok2, d2 = pcall(function()
        return rangefinder:distance_cm()
    end)
    status("distance_cm: " .. tostring(ok2) .. " / " .. tostring(d2))

    local ok3, d3 = pcall(function()
        return rangefinder:distance()
    end)
    status("distance: " .. tostring(ok3) .. " / " .. tostring(d3))

    return update, UPDATE_RATE_MS
end

status("DISTANCE FUNCTION TEST")

return update, UPDATE_RATE_MS