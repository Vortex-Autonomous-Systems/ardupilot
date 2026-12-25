-- Vortex autotest script: a script sends DO_GRIPPER with values that are not
-- 0 and not 1, and also with the two good values. SCR_USER1 is the number of
-- the value in the list. The script then sets SCR_USER1 back to 0.
-- Only for the autotest; never install it on a vehicle.
local MAV_CMD_DO_GRIPPER = 211
local ACTIONS = { 0.5, -0.5, 1.5, 0/0, 2, 256, 1, 0 }
local request = Parameter("SCR_USER1")

local function update()
  local number = math.floor(request:get() + 0.5)
  local action = ACTIONS[number]
  if action then
    request:set(0)
    local result = gcs:run_command_int(MAV_CMD_DO_GRIPPER, { p1 = 1, p2 = action })
    gcs:send_text(6, string.format("VortexGripperValues: %d gives %s", number, tostring(result)))
  end
  return update, 200
end

gcs:send_text(6, "VortexGripperValues: started")
return update, 1000
