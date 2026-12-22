/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../utilities/indexTypes.hpp"
// The native HELICS API ships the same GMLC time types under its own include path.
#ifdef GRIDDYN_USE_HELICS_TIME_HEADER
#    include "helics/utilities/timeRepresentation.hpp"
#else
#    include "gmlc/utilities/timeRepresentation.hpp"
#endif
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

namespace griddyn {
constexpr double kBigNum(1e49);  //!< a very large number
constexpr int kBigINT(0x7EDCBA98);  //!< a big arbitrary integer

constexpr double kHalfBigNum(kBigNum / 2.0);  //!< half of a very big number

constexpr double kNullVal(-1.456e47);  //!< a very large negative number used for an empty value

#define FUNCTION_EXECUTION_SUCCESS (0)
#define FUNCTION_EXECUTION_FAILURE (-1)

// bookkeeping object changes
#define UPDATE_TIME_CHANGE (1435)
#define OBJECT_NAME_CHANGE (1445)
#define OBJECT_ID_CHANGE (1446)
#define OBJECT_IS_SEARCHABLE (1455)
#define UPDATE_REQUIRED (2010)  //!< indicator that an object is using an update function
#define UPDATE_NOT_REQUIRED                                                                        \
    (2011)  //!< indicator that an object is no longer using an update function

/** enumeration of print levels for logging
 */
#ifdef ERROR
#    pragma push_macro("ERROR")
#    undef ERROR
#    define GRIDDYN_RESTORE_ERROR_MACRO
#endif
#ifdef WARNING
#    pragma push_macro("WARNING")
#    undef WARNING
#    define GRIDDYN_RESTORE_WARNING_MACRO
#endif
#ifdef DEBUG
#    pragma push_macro("DEBUG")
#    undef DEBUG
#    define GRIDDYN_RESTORE_DEBUG_MACRO
#endif
#ifdef TRACE
#    pragma push_macro("TRACE")
#    undef TRACE
#    define GRIDDYN_RESTORE_TRACE_MACRO
#endif
enum class PrintLevel : int {
    NO_PRINT = 0,  //!< never print
    no_print = NO_PRINT,  // NOLINT(readability-identifier-naming)
    ERROR = 1,  //!< only print errors
    error = ERROR,  // NOLINT(readability-identifier-naming)
    WARNING = 2,  //!< print/log warning and errors
    warning = WARNING,  // NOLINT(readability-identifier-naming)
    SUMMARY = 3,  //!< print a summary
    summary = SUMMARY,  // NOLINT(readability-identifier-naming)
    NORMAL = 4,  //!< default print level
    normal = NORMAL,  // NOLINT(readability-identifier-naming)
    DEBUG = 5,  //!< debug level prints
    debug = DEBUG,  // NOLINT(readability-identifier-naming)
    TRACE = 6,  //!< trace level printing
    trace = TRACE,  // NOLINT(readability-identifier-naming)
};

#ifdef GRIDDYN_RESTORE_TRACE_MACRO
#    pragma pop_macro("TRACE")
#    undef GRIDDYN_RESTORE_TRACE_MACRO
#endif
#ifdef GRIDDYN_RESTORE_DEBUG_MACRO
#    pragma pop_macro("DEBUG")
#    undef GRIDDYN_RESTORE_DEBUG_MACRO
#endif
#ifdef GRIDDYN_RESTORE_WARNING_MACRO
#    pragma pop_macro("WARNING")
#    undef GRIDDYN_RESTORE_WARNING_MACRO
#endif
#ifdef GRIDDYN_RESTORE_ERROR_MACRO
#    pragma pop_macro("ERROR")
#    undef GRIDDYN_RESTORE_ERROR_MACRO
#endif

/// a type used for an id code of an object
using id_type_t = std::int64_t;

/// Sentinel for an invalid object identifier.
constexpr auto invalid_id_value = std::numeric_limits<id_type_t>::min();
/// Simulation time representation with a resolution of one nanosecond.
using CoreTime = TimeRepresentation<count_time<9>>;
/// Collection of text strings used in property and name queries.
using stringVec = std::vector<std::string>;

/** commonly used time expressions*/
constexpr CoreTime maxTime = CoreTime::maxVal();
/// Smallest representable simulation time.
constexpr CoreTime negTime = CoreTime::minVal();
/// Zero-valued simulation time.
constexpr CoreTime timeZero = CoreTime::zeroVal();

/// Simulation duration of one second.
constexpr CoreTime timeOneSecond(1.0);

/// Simulation duration of one day, in seconds.
constexpr CoreTime kDayLength(86400.0f);
/// Small time increment used for simulation comparisons.
constexpr CoreTime kSmallTime(1e-7);
/// Short time interval used for event and solver operations.
constexpr CoreTime kShortTime(1e-6);

/// Construct a simulation time from a literal number of seconds.
constexpr CoreTime operator""_t(long double val)
{
    return CoreTime(val);
}

// create an inline check for valid indices
#ifdef UNSIGNED_INDEXING
template<class VX>
inline bool isValidIndex(index_t index, const std::vector<VX>& vector_obj)
{
    return (index < static_cast<count_t>(vector_obj.size()));
}
#else
/// Check whether a signed index falls within a vector's valid index range.
template<class VX>
inline bool isValidIndex(index_t index, const std::vector<VX>& vector_obj)
{
    return ((index >= 0) && (index < static_cast<count_t>(vector_obj.size())));
}
#endif

/// Check whether an integral index falls within a vector's valid index range.
template<class IND, class VX>
inline bool isValidIndex(IND index, const std::vector<VX>& vector_obj)
{
    return ((index >= 0) && (index < static_cast<IND>(vector_obj.size())));
}
}  // namespace griddyn
