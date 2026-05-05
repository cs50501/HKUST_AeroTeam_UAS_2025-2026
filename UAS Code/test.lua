function update()
    gcs:send_text(6, "Lua script is running")
    return update, 1000
end

return update, 1000