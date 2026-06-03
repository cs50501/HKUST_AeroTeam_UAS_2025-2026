local function update()
    gcs:send_text(5, "MIN TEST: running")
    return update, 1000
end

gcs:send_text(5, "MIN TEST: loaded")

return update, 1000