local UPDATE_RATE_MS = 1000

local function status(msg)
    gcs:send_text(5, "RF DEBUG: " .. msg)
end

function update()
    status("script is running")

    if rangefinder == nil then
        status("rangefinder object is NIL")
        return update, UPDATE_RATE_MS
    end

    status("rangefinder object exists")

    return update, UPDATE_RATE_MS
end

status("RF DEBUG SCRIPT LOADED")

return update, UPDATE_RATE_MS