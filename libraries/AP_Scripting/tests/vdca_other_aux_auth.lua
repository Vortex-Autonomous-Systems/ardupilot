--[[
  Test input for vortex_cloud_arm_auth.lua: another script's arming check
  (like arming-checks.lua) that always refuses. The pilot outranks only the
  cloud arming lock, so this refusal must still stop arming with the sticks
  or an RC switch. Only for the autotest; never install it on a vehicle.
--]]

local auth_id = arming:get_aux_auth_id()
assert(auth_id, "no aux auth id")

gcs:send_text(6, "VDCA other check loaded")

local function update()
    arming:set_aux_auth_failed(auth_id, "VDCA test: other check refused")
    return update, 100
end

return update()
