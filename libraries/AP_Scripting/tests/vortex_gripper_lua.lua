-- Vortex F-9 autotest script: a script commands the MAVLink gripper
-- through gcs:run_command_int, the generic command binding (there is no
-- AP_Gripper binding). SCR_USER1 = 1 grabs, 2 releases; the script then
-- sets SCR_USER1 back to 0, so each request runs one time.
-- Only for the autotest; never install it on a vehicle.
local MAV_CMD_DO_GRIPPER = 211
local GRIPPER_ACTION_RELEASE = 0
local GRIPPER_ACTION_GRAB = 1
local request = Parameter("SCR_USER1")

local function update()
  local r = math.floor(request:get() + 0.5)
  if r == 1 or r == 2 then
    request:set(0)
    local action = GRIPPER_ACTION_GRAB
    if r == 2 then
      action = GRIPPER_ACTION_RELEASE
    end
    local result = gcs:run_command_int(MAV_CMD_DO_GRIPPER, { p1 = 1, p2 = action })
    gcs:send_text(6, string.format("VortexGripperLua: action %d result %s", action, tostring(result)))
  end
  return update, 200
end

gcs:send_text(6, "VortexGripperLua: started")
return update, 1000
