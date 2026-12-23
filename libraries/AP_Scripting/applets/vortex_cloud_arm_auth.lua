--[[
  vortex_cloud_arm_auth.lua: arming authorisation for cloud flights

  vortex-contracts cloud-gcs-c2-relay section 8.6.3 (FW-G12). While
  VDCA_ENABLE is 1 (written by the ground station when it applies a cloud
  session), arming is refused until the station sends
  MAV_CMD_ARM_AUTHORIZATION_REQUEST (3001) on a link that enforces MAVLink
  signing. A valid 3001 opens a 5 second window for one arm. While
  VDCA_ENABLE is 0, arming is unaffected. The pilot outranks the cloud:
  arming with the sticks or an RC switch skips this check
  (arming:set_aux_auth_pilot_exempt). Other scripts' arming checks still
  apply to the sticks.
  Disarming and emergency stops never pass through it.

  The script answers every 3001 itself with a COMMAND_ACK: ACCEPTED with
  result_param2 = 5 (the window in seconds), or DENIED. The station arms only
  on ACCEPTED, so the ACK is the evidence that the script is running.

  Each "passed" answer of the script is valid for PASS_TIMEOUT_MS. The
  script repeats it in each run. If the script stops, the vehicle waits for
  the authorisation again: only the sticks or an RC switch can then arm.

  It must be the only script that reads MAVLink (mavlink:receive_chan):
  received messages go to one buffer shared by every script.
--]]

local PARAM_TABLE_KEY = 75
local PARAM_TABLE_PREFIX = "VDCA_"

local MAV_CMD_ARM_AUTHORIZATION_REQUEST = 3001
local MAV_RESULT_ACCEPTED = 0
local MAV_RESULT_DENIED = 2
local MAV_SEVERITY_ERROR = 3
local MAV_SEVERITY_WARNING = 4
local MAV_SEVERITY_INFO = 6

local WINDOW_MS = 5000
local WINDOW_S = 5
local PERIOD_MS = 100
-- 20 runs of this script. A slow run of another script does not reach it
local PASS_TIMEOUT_MS = 2000
-- the most messages that one run reads. The receive buffer has 4 places, so
-- a run can read more only while new messages arrive
local MAX_MESSAGES = 8
local NOT_AUTHORISED = "Cloud: launch not authorised"

--[[
  // @Param: VDCA_ENABLE
  // @DisplayName: Cloud arming authorisation
  // @Description: 1 refuses arming until the ground station authorises it with MAV_CMD_ARM_AUTHORIZATION_REQUEST (3001) on a signed link; arming with the sticks or an RC switch is never refused. Written by the ground station when it applies a cloud session, cleared at take-back and at every boot. 0 leaves arming unaffected.
  // @Values: 0:Off,1:Enforce
  // @User: Standard

  // @Param: VDCA_STATE
  // @DisplayName: Cloud arming lock state
  // @Description: Written by the script, not by people: 1 once the lock VDCA_ENABLE asks for is in force (arming refused without a 3001), 0 once it is off. The ground station reads it back to confirm a lock it applied, as STATUSTEXT can be lost.
  // @Values: 0:Off,1:Enforcing
  // @ReadOnly: True
  // @User: Advanced
--]]

local mavlink_msgs
local COMMAND_LONG_ID
local msg_map = {}
local VDCA_ENABLE
local VDCA_STATE
local auth_id

--[[
  Start-up. Any failure here must not block arming: an uncaught Lua error
  makes the scripting pre-arm check refuse every arm, and an aux auth id
  without an answer does the same. So every step that can fail is caught,
  and the aux auth id is taken last and answered at once. A script that
  did not start leaves arming untouched; a cloud launch still fails safe,
  because nobody answers its 3001 with ACCEPTED.
--]]
local function setup()
    mavlink_msgs = require("MAVLink/mavlink_msgs")
    COMMAND_LONG_ID = mavlink_msgs.get_msgid("COMMAND_LONG")
    msg_map[COMMAND_LONG_ID] = "COMMAND_LONG"

    if not param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 2) then
        error("could not add param table")
    end
    if not param:add_param(PARAM_TABLE_KEY, 1, "ENABLE", 0) then
        error("could not add VDCA_ENABLE")
    end
    if not param:add_param(PARAM_TABLE_KEY, 2, "STATE", 0) then
        error("could not add VDCA_STATE")
    end
    VDCA_ENABLE = Parameter(PARAM_TABLE_PREFIX .. "ENABLE")
    VDCA_STATE = Parameter(PARAM_TABLE_PREFIX .. "STATE")
    VDCA_STATE:set(0)

    -- a cloud session never survives a reboot: start unlocked, so that a
    -- lock left on by a power loss cannot keep anyone from arming. The
    -- station applies the session again before a cloud launch; until it
    -- does, 3001 is refused and the launch fails safe.
    if VDCA_ENABLE:get() ~= 0 then
        VDCA_ENABLE:set_and_save(0)
        gcs:send_text(MAV_SEVERITY_INFO, "Cloud arming lock cleared at boot")
    end

    -- the core has no 3001 handler and would answer UNSUPPORTED
    if not mavlink:block_command(MAV_CMD_ARM_AUTHORIZATION_REQUEST) then
        error("could not block 3001")
    end
    mavlink:init(4, 1)
    if not mavlink:register_rx_msgid(COMMAND_LONG_ID) then
        error("could not register COMMAND_LONG")
    end

    -- if every aux auth id is taken, get_aux_auth_id would refuse every
    -- arm ("Too many auxiliary authorisers"); this one just gives up
    local id = arming:get_aux_auth_id_if_free()
    if id == nil then
        error("no aux auth id free")
    end
    auth_id = id
    -- passed before anything else that could fail, so a failure leaves arming unaffected
    arming:set_aux_auth_passed(auth_id)
    arming:set_aux_auth_pilot_exempt(auth_id)
    arming:set_aux_auth_timeout(auth_id, PASS_TIMEOUT_MS)
end

local setup_ok, setup_err = pcall(setup)
if not setup_ok then
    gcs:send_text(MAV_SEVERITY_WARNING, "VDCA not started: " .. tostring(setup_err))
    gcs:send_text(MAV_SEVERITY_WARNING, "VDCA: arming unaffected, cloud launch refused")
    local function idle()
        return idle, 10000
    end
    return idle, 10000
end

local window_start_ms = nil   -- set while an authorisation window is open
local was_armed = arming:is_armed()
-- the lock state last announced; the boot clear leaves it off
local was_enforcing = false

-- any value but 0 enforces, so an odd value fails closed
local function enforcing()
    return VDCA_ENABLE:get() ~= 0
end

local function window_open()
    return window_start_ms ~= nil and (millis() - window_start_ms) < WINDOW_MS
end

local function send_ack(chan, cmd, result, result_param2)
    local ack = {}
    ack.command = cmd.command
    ack.result = result
    ack.progress = 0
    ack.result_param2 = result_param2
    ack.target_system = cmd.sysid
    ack.target_component = cmd.compid
    mavlink:send_chan(chan, mavlink_msgs.encode("COMMAND_ACK", ack))
end

-- true if a 3001 received on chan may authorise an arm
local function authorisation_valid(cmd, chan)
    if not enforcing() then
        -- no cloud session applied: nothing to authorise
        return false
    end
    -- channel 0 (USB) accepts unsigned messages, and any other channel
    -- only drops them while a signing key is loaded for it: no key, or
    -- MAV<n>_OPTIONS bit 0 set at boot, means an unsigned link
    if chan == 0 then
        return false
    end
    if not gcs:channel_signing_active(chan) then
        return false
    end
    local my_sysid = param:get("MAV_SYSID")
    local gcs_sysid = param:get("MAV_GCS_SYSID")
    if my_sysid == nil or gcs_sysid == nil then
        return false
    end
    if cmd.sysid ~= math.floor(gcs_sysid) then
        return false
    end
    if cmd.target_system ~= math.floor(my_sysid) then
        return false
    end
    if math.floor(cmd.param1 + 0.5) ~= math.floor(my_sysid) then
        return false
    end
    return true
end

local function handle_mavlink()
    for _ = 1, MAX_MESSAGES do
        local msg, chan = mavlink:receive_chan()
        if msg == nil then
            return
        end
        -- the receive buffer is shared by every script: anything another
        -- script registered for is skipped before decoding (decode errors
        -- on message ids it has no name for)
        local cmd = nil
        if mavlink_msgs.decode_header(msg).msgid == COMMAND_LONG_ID then
            cmd = mavlink_msgs.decode(msg, msg_map)
        end
        if cmd ~= nil and cmd.command == MAV_CMD_ARM_AUTHORIZATION_REQUEST then
            if authorisation_valid(cmd, chan) then
                window_start_ms = millis()
                arming:set_aux_auth_passed(auth_id)
                send_ack(chan, cmd, MAV_RESULT_ACCEPTED, WINDOW_S)
                gcs:send_text(MAV_SEVERITY_INFO, "Cloud: launch authorised")
            else
                send_ack(chan, cmd, MAV_RESULT_DENIED, 0)
            end
        end
    end
end

local function update_authorisation()
    local armed = arming:is_armed()
    if armed and not was_armed then
        -- one arm per authorisation
        window_start_ms = nil
    end
    was_armed = armed

    -- VDCA_ENABLE is read once per tick: the main thread can write it at any
    -- moment, and VDCA_STATE must describe the aux auth state set here
    local now_enforcing = enforcing()
    if not now_enforcing then
        window_start_ms = nil
        arming:set_aux_auth_passed(auth_id)
    elseif window_open() then
        arming:set_aux_auth_passed(auth_id)
    else
        window_start_ms = nil
        arming:set_aux_auth_failed(auth_id, NOT_AUTHORISED)
    end

    -- the station confirms a lock or unlock with VDCA_STATE (re-readable)
    -- and the text below; both change only after the new aux auth state
    -- above is in force, in the same tick. VDCA_STATE is put back if
    -- anything else writes it.
    local state = now_enforcing and 1 or 0
    if VDCA_STATE:get() ~= state then
        VDCA_STATE:set(state)
    end
    if now_enforcing ~= was_enforcing then
        was_enforcing = now_enforcing
        gcs:send_text(MAV_SEVERITY_INFO, now_enforcing and "Cloud: arming lock on" or "Cloud: arming lock off")
    end
end

local function update()
    handle_mavlink()
    update_authorisation()
end

-- a Lua error must never stop the script: arming would stay in whatever
-- state it was last set to. Fail closed and carry on.
local function protected_update()
    local ok, err = pcall(update)
    if not ok then
        gcs:send_text(MAV_SEVERITY_ERROR, "VDCA: " .. tostring(err))
        window_start_ms = nil
        -- fail closed while enforcing, and unlock again once the station
        -- writes VDCA_ENABLE 0, even if the errors carry on
        pcall(function()
            if VDCA_ENABLE:get() ~= 0 then
                arming:set_aux_auth_failed(auth_id, NOT_AUTHORISED)
                VDCA_STATE:set(1)
            else
                arming:set_aux_auth_passed(auth_id)
                VDCA_STATE:set(0)
            end
        end)
    end
    return protected_update, PERIOD_MS
end

gcs:send_text(MAV_SEVERITY_INFO, "Cloud arming authorisation loaded")

return protected_update()
