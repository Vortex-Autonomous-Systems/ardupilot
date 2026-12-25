/*
  Vortex (R4): a list of rally points in memory, for an upload that replaces
  the stored points in one step.

  An upload puts each point into this list and does not touch the stored
  points. AP_Rally::replace_points() then writes the complete list. If the
  upload stops before that, the stored points are as before.
 */
#pragma once

#include "AP_Rally.h"

#if HAL_RALLY_ENABLED

class AP_Rally_PointList
{
public:
    AP_Rally_PointList() {}
    ~AP_Rally_PointList() { clear(); }

    CLASS_NO_COPY(AP_Rally_PointList);

    // start a list for the points first to first+count-1. After the change
    // there are total points. Returns false if there is no memory
    bool begin(uint16_t first, uint16_t count, uint16_t total) WARN_IF_UNUSED;

    // free the memory. The list is then empty
    void clear();

    // add the next point. index is its place in the stored points. Returns
    // false if this is not the index of the next point
    bool append(uint16_t index, const RallyLocation &point) WARN_IF_UNUSED;

    // true if the list has each point that begin() announced. An empty list
    // with no begin() is not complete, so that it cannot erase the points
    bool complete() const { return _begun && _filled == _count; }

    uint16_t first() const { return _first; }
    uint16_t count() const { return _count; }
    uint16_t end() const { return _first + _count; }    // index after the last point
    uint16_t total() const { return _total; }
    const RallyLocation *points() const { return _points; }

protected:
    // a test replaces this to have no memory
    virtual RallyLocation *allocate(uint16_t count);

private:
    RallyLocation *_points = nullptr;
    bool _begun = false;
    uint16_t _first = 0;
    uint16_t _count = 0;
    uint16_t _total = 0;
    uint16_t _filled = 0;       // number of points that append() took
};

#endif  // HAL_RALLY_ENABLED
