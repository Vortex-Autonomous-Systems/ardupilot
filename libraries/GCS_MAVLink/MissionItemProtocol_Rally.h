#pragma once

#include <AP_Rally/AP_Rally.h>

#if HAL_RALLY_ENABLED

#include "MissionItemProtocol.h"

#include <AP_Rally/AP_Rally_PointList.h>

// Vortex (R4): an upload is all or nothing. Each received point goes into a
// list in memory. When the list is complete, it replaces the stored points
// in one step (AP_Rally::replace_points()). An upload that stops, that has a
// wrong point or that gets no memory does not change the stored points.
class MissionItemProtocol_Rally : public MissionItemProtocol {
public:
    MissionItemProtocol_Rally(class AP_Rally &_rally) :
        rally(_rally) {}
    // truncate() does nothing: the stored points stay until complete()
    void truncate(const mavlink_mission_count_t &packet) override {}
    MAV_MISSION_TYPE mission_type() const override { return MAV_MISSION_TYPE_RALLY; }

    MAV_MISSION_RESULT complete(const GCS_MAVLINK &_link) override;
    void timeout() override;
    // refused() is called by the base class if a point is refused
    void refused(const GCS_MAVLINK &_link, uint16_t seq) override;

    /*
      static function to get rally item as mavlink_mission_item_int_t
    */
    static bool get_item_as_mission_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet);

    static MAV_MISSION_RESULT convert_MISSION_ITEM_INT_to_RallyLocation(const mavlink_mission_item_int_t &cmd, class RallyLocation &ret) WARN_IF_UNUSED;

protected:

    ap_message next_item_ap_message_id() const override {
        return MSG_NEXT_MISSION_REQUEST_RALLY;
    }
    bool clear_all_items() override WARN_IF_UNUSED;

private:
    AP_Rally &rally;

    // the points of the active upload
    AP_Rally_PointList points;

    // the active upload is a partial list: it changes some of the stored
    // points, which must not change before the upload is complete
    bool partial;
    uint32_t partial_change_time_ms;    // AP_Rally::last_change_time_ms() at the start
    uint8_t partial_total;              // the number of stored points at the start

    MAV_MISSION_RESULT allocate_receive_resources(const uint16_t count) override WARN_IF_UNUSED;
    MAV_MISSION_RESULT allocate_update_resources(const uint16_t first, const uint16_t last) override WARN_IF_UNUSED;
    MAV_MISSION_RESULT allocate_points(uint16_t first, uint16_t count, uint16_t total) WARN_IF_UNUSED;
    void free_upload_resources() override;

    // the number of stored points. While an upload is active, the number of
    // points after the upload
    uint16_t item_count() const override;
    uint16_t max_items() const override;

    MAV_MISSION_RESULT replace_item(const mavlink_mission_item_int_t&) override WARN_IF_UNUSED;
    MAV_MISSION_RESULT append_item(const mavlink_mission_item_int_t&) override WARN_IF_UNUSED;

    MAV_MISSION_RESULT get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet) override WARN_IF_UNUSED;

};

#endif  // HAL_RALLY_ENABLED
