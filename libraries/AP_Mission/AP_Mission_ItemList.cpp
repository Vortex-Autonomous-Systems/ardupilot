/*
  Vortex (R4): a list of mission items in memory, see AP_Mission_ItemList.h
 */
#include "AP_Mission_ItemList.h"

#if AP_MISSION_ENABLED

#include <string.h>

bool AP_Mission_ItemList::begin(uint16_t first, uint16_t count, uint16_t total)
{
    clear();

    if (count > 0) {
        const uint32_t size = uint32_t(count) * AP_MISSION_EEPROM_COMMAND_SIZE;
        _data = allocate(size);
        if (_data == nullptr) {
            return false;
        }
        memset(_data, 0, size);
    }
    _first = first;
    _count = count;
    _total = total;
    _begun = true;
    return true;
}

void AP_Mission_ItemList::clear()
{
    delete[] _data;
    _data = nullptr;
    _begun = false;
    _first = 0;
    _count = 0;
    _total = 0;
    _filled = 0;
}

MAV_MISSION_RESULT AP_Mission_ItemList::append(const AP_Mission::Mission_Command &cmd)
{
    if (_filled >= _count || cmd.index != _first + _filled) {
        return MAV_MISSION_INVALID_SEQUENCE;
    }

    // a jump must go to an item of the new mission, and not to home
    if (cmd.id == MAV_CMD_DO_JUMP &&
        (cmd.content.jump.target == 0 || cmd.content.jump.target >= _total)) {
        return MAV_MISSION_ERROR;
    }

    if (cmd.index != 0) {
        AP_Mission::pack_cmd(cmd, &_data[uint32_t(_filled) * AP_MISSION_EEPROM_COMMAND_SIZE]);
    }
    _filled++;
    return MAV_MISSION_ACCEPTED;
}

const uint8_t *AP_Mission_ItemList::item(uint16_t index) const
{
    if (index < _first || index >= end()) {
        return nullptr;
    }
    return &_data[uint32_t(index - _first) * AP_MISSION_EEPROM_COMMAND_SIZE];
}

uint8_t *AP_Mission_ItemList::allocate(uint32_t size)
{
    return NEW_NOTHROW uint8_t[size];
}

#endif  // AP_MISSION_ENABLED
