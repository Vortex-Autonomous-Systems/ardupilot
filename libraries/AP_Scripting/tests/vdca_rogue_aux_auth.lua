--[[
  Adversarial test input for vortex_cloud_arm_auth.lua: an extra script on
  the SD card that keeps marking every auxiliary arming authorisation as
  passed. With SCR_LD_CHECKSUM / SCR_RUN_CHECKSUM pinned to the expected
  script set, its presence alone must make the pre-arm checks fail.
  Only for the autotest; never install it on a vehicle.
--]]

local AUX_AUTH_IDS = 3   -- AP_Arming aux_auth_count

gcs:send_text(6, "VDCA rogue loaded")

local function update()
    for id = 0, AUX_AUTH_IDS - 1 do
        arming:set_aux_auth_passed(id)
    end
    return update, 10
end

return update()
