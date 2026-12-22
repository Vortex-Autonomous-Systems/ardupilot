/*
  Vortex (R4): a list of mission items in memory, for an upload that
  replaces the stored mission in one step.

  An upload puts each item into this list and does not touch the stored
  mission. AP_Mission::replace_items() then writes the complete list. If the
  upload stops before that, the stored mission is as before.

  The list holds each item in its storage format. Thus the list is small (15
  bytes for each item), and a comparison with the stored item is exact.
 */
#pragma once

#include "AP_Mission.h"

class AP_Mission_ItemList
{
public:
    AP_Mission_ItemList() {}
    ~AP_Mission_ItemList() { clear(); }

    CLASS_NO_COPY(AP_Mission_ItemList);

    // start a list for the items first to first+count-1 of a mission that
    // has total items after the change. Each number includes item 0 (home).
    // Returns false if there is no memory for the items
    bool begin(uint16_t first, uint16_t count, uint16_t total) WARN_IF_UNUSED;

    // free the memory. The list is then empty
    void clear();

    // add the next item. The items come in their order. A result that is
    // not MAV_MISSION_ACCEPTED tells why the list does not take the item
    MAV_MISSION_RESULT append(const AP_Mission::Mission_Command &cmd) WARN_IF_UNUSED;

    // true if the list has each item that begin() announced. An empty list
    // with no begin() is not complete, so that it cannot erase a mission
    bool complete() const { return _begun && _filled == _count; }

    uint16_t first() const { return _first; }
    uint16_t end() const { return _first + _count; }    // index after the last item
    uint16_t total() const { return _total; }

    // the item with this mission index in its storage format, nullptr if it
    // is not in the list. Item 0 (home) has no content: AP_Mission never
    // takes home from an upload
    const uint8_t *item(uint16_t index) const;

protected:
    // a test replaces this to have no memory
    virtual uint8_t *allocate(uint32_t size);

private:
    uint8_t *_data = nullptr;
    bool _begun = false;
    uint16_t _first = 0;
    uint16_t _count = 0;
    uint16_t _total = 0;
    uint16_t _filled = 0;       // number of items that append() took
};
