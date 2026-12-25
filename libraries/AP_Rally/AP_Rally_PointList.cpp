/*
  Vortex (R4): a list of rally points in memory, see AP_Rally_PointList.h
 */
#include "AP_Rally_PointList.h"

#if HAL_RALLY_ENABLED

bool AP_Rally_PointList::begin(uint16_t first, uint16_t count, uint16_t total)
{
    clear();

    if (count > 0) {
        _points = allocate(count);
        if (_points == nullptr) {
            return false;
        }
    }
    _first = first;
    _count = count;
    _total = total;
    _begun = true;
    return true;
}

void AP_Rally_PointList::clear()
{
    delete[] _points;
    _points = nullptr;
    _begun = false;
    _first = 0;
    _count = 0;
    _total = 0;
    _filled = 0;
}

bool AP_Rally_PointList::append(uint16_t index, const RallyLocation &point)
{
    if (_filled >= _count || index != _first + _filled) {
        return false;
    }
    _points[_filled++] = point;
    return true;
}

RallyLocation *AP_Rally_PointList::allocate(uint16_t count)
{
    return NEW_NOTHROW RallyLocation[count];
}

#endif  // HAL_RALLY_ENABLED
