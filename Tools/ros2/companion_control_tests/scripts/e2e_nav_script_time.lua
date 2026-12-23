-- Vortex F-19 (script item fault): the Lua script of the companion control
-- scenario script_item_is_not_the_control_of_the_companion
-- (Tools/ros2/companion_control_tests/scenarios_copter_mission.py).
--
-- In a NAV_SCRIPT_TIME item of a mission the script keeps the item for
-- arg1 seconds, then it ends the item. It sends no target: the guided
-- sub-mode of the item holds the position. It tells the station when the
-- item starts and when it ends the item.

local MAV_SEVERITY_INFO = 6

local active_id = nil
local start_ms = nil
local done_id = nil

local function update()
  local id, _, arg1 = vehicle:nav_script_time()
  if not id or not arg1 then
    return update, 100
  end
  if id ~= active_id then
    active_id = id
    start_ms = millis()
    gcs:send_text(MAV_SEVERITY_INFO, string.format("e2e script item started (%d)", id))
    return update, 100
  end
  local started = start_ms
  if started and id ~= done_id and (millis() - started):tofloat() > arg1 * 1000 then
    done_id = id
    vehicle:nav_script_time_done(id)
    gcs:send_text(MAV_SEVERITY_INFO, string.format("e2e script item done (%d)", id))
  end
  return update, 100
end

return update, 1000
