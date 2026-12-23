/*
  Vortex F-19: the value of a parameter write over DDS. ROS sends a 64 bit
  integer or a double. AP_Param has a float and three integer types. These
  functions do not depend on DDS: their unit tests build and run on every
  board.
 */
#pragma once

#include <float.h>

#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>

namespace AP_DDS_Param_Value
{

// Narrow a value to a float. Returns false if the value is not finite, or
// if it does not fit: the float would then not be finite
inline bool to_float(const double value, float &value_out)
{
    if (!isfinite(value) || value > double(FLT_MAX) || value < -double(FLT_MAX)) {
        return false;
    }
    value_out = float(value);
    return isfinite(value_out);
}

// true for a parameter type that has one number
inline bool type_supported(const enum ap_var_type type)
{
    return type == AP_PARAM_INT8 || type == AP_PARAM_INT16 || type == AP_PARAM_INT32 || type == AP_PARAM_FLOAT;
}

// Set a parameter in RAM as PARAM_SET of MAVLink does: a value outside the
// range of an integer type becomes the limit of the range
inline void set(AP_Param &param, const enum ap_var_type type, float value)
{
    if (type == AP_PARAM_INT32) {
        // the largest float below 2^31. The limit of set_float(), INT32_MAX,
        // is 2^31 as a float. That value does not fit in an int32
        value = MIN(value, 2147483520.0f);
    }
    param.set_float(value, type);
}

} // namespace AP_DDS_Param_Value
