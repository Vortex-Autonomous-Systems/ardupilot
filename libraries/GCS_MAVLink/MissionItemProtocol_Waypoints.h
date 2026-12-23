#pragma once

#include "MissionItemProtocol.h"

#include <AP_Mission/AP_Mission_ItemList.h>

// Vortex (R4): an upload is all or nothing. Each received item goes into a
// list in memory. When the list is complete, it replaces the stored items
// in one step (AP_Mission::replace_items()). An upload that stops, that has
// a wrong item or that gets no memory does not change the stored mission.
class MissionItemProtocol_Waypoints : public MissionItemProtocol {
public:
    MissionItemProtocol_Waypoints(class AP_Mission &_mission) :
        mission(_mission) {}

    // mission_type returns the MAV_MISSION mavlink enumeration value
    // which this module is responsible for handling
    MAV_MISSION_TYPE mission_type() const override {
        return MAV_MISSION_TYPE_MISSION;
    }

    // complete() is called by the base class after all waypoints have
    // been received.  _link is the link which the last item was
    // transfered on. It replaces the stored items.
    MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link) override;
    // timeout() is called by the base class in the case that the GCS
    // does not transfer all waypoints to the vehicle.
    void timeout() override;
    // refused() is called by the base class if an item is refused
    void refused(const GCS_MAVLINK &_link, uint16_t seq) override;
    // truncate() does nothing: the stored mission stays until complete()
    void truncate(const mavlink_mission_count_t &packet) override {}

protected:

    // clear_all_items() is called to clear all items on the vehicle
    bool clear_all_items() override WARN_IF_UNUSED;

    // next_item_ap_message_id returns an item from the ap_message
    // enumeration which (when acted upon by the GCS class) will send
    // a mavlink message to the GCS requesting it upload the next
    // required waypoint.
    ap_message next_item_ap_message_id() const override {
        return MSG_NEXT_MISSION_REQUEST_WAYPOINTS;
    }

private:
    AP_Mission &mission;

    // the items of the active upload
    AP_Mission_ItemList items;

    // the active upload is a partial list: it changes some items of the
    // stored mission, which must not change before the upload is complete
    bool partial;
    uint32_t partial_change_time_ms;    // AP_Mission::last_change_time_ms() at the start

    MAV_MISSION_RESULT allocate_receive_resources(const uint16_t count) override WARN_IF_UNUSED;
    MAV_MISSION_RESULT allocate_update_resources(const uint16_t first, const uint16_t last) override WARN_IF_UNUSED;
    MAV_MISSION_RESULT allocate_items(uint16_t first, uint16_t count, uint16_t total) WARN_IF_UNUSED;
    void free_upload_resources() override;

    // append_item() is called by the base class to add the supplied
    // item to the end of the list of items.
    MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t &) override WARN_IF_UNUSED;

    // support for GCS getting waypoints etc from us:
    MAV_MISSION_RESULT get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet) override WARN_IF_UNUSED;

    // item_count() returns the number of stored items. While an upload is
    // active it returns the number of items after the upload
    uint16_t item_count() const override;

    // item_count() returns the maximum number of items which could be
    // stored on-board
    uint16_t max_items() const override;

    // replace_item() adds an item to the list of the upload
    MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t &) override WARN_IF_UNUSED;

};

