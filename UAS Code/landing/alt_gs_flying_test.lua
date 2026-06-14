-- ============================================
-- Altitude + Groundspeed + Flying Status Test
-- Prints every 5 seconds to GCS Messages
-- ============================================

function update()

    -- Altitude above home, metres
    local altitude = 0
    local rel_alt = ahrs:get_relative_position_D_home()

    if rel_alt then
        altitude = -rel_alt
    end

    -- Groundspeed, m/s
    local groundspeed = 0
    local gs_vector = ahrs:groundspeed_vector()

    if gs_vector then
        groundspeed = gs_vector:length()
    end

    -- ArduPilot likely flying status
    local flying = vehicle:get_likely_flying()

    local flying_text = "FALSE"
    if flying then
        flying_text = "TRUE"
    end

    gcs:send_text(
        0,
        string.format(
            "ALT: %.2f m | GS: %.2f m/s | FLYING: %s",
            altitude,
            groundspeed,
            flying_text
        )
    )

    return update, 5000
end

gcs:send_text(0, "ALT/GS/FLYING test script started")

return update()