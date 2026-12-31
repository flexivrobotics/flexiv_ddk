/**
 * @file utility.hpp
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 */

#ifndef FLEXIV_DDK_UTILITY_HPP_
#define FLEXIV_DDK_UTILITY_HPP_

#include "data.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>
namespace flexiv {
namespace ddk {
namespace utility {

/**
 * @brief Check whether one primitive state is true.
 * @param[in] primitive_states Primitive states.
 * @param[in] state_name Primitive state name to check, e.g. "reachedTarget".
 * @return True if the state exists and is true, or is an integer state that is non-zero.
 */
inline bool PrimitiveStateTrue(
    const PrimitiveStates& primitive_states, const std::string& state_name)
{
    const auto state_it = primitive_states.names_and_values.find(state_name);
    if (state_it == primitive_states.names_and_values.end()) {
        return false;
    }

    // "BOOL" states arrive as bool. Integer states still count when non-zero
    if (const auto* flag = std::get_if<bool>(&state_it->second)) {
        return *flag;
    }
    if (const auto* number = std::get_if<int>(&state_it->second)) {
        return *number != 0;
    }
    return false;
}

/**
 * @brief Convert an std::vector to a string.
 * @param[in] vec std::vector of any type and size.
 * @param[in] decimal Decimal places to keep for each number in the vector.
 * @param[in] trailing_space Whether to include a space after the last element.
 * @param[in] separator Character to separate between numbers.
 * @return A string with format "vec[0] vec[1] ... vec[n] ", i.e. each element
 * followed by a space, including the last one if trailing_space = true.
 */
template <typename T>
inline std::string Vec2Str(const std::vector<T>& vec, size_t decimal = 3,
    bool trailing_space = true, const std::string& separator = " ")
{
    if (vec.empty()) {
        return "";
    }

    std::stringstream ss;
    ss.precision(decimal);
    ss << std::fixed;

    for (size_t i = 0; i < vec.size(); ++i) {
        if (i > 0) {
            ss << separator;
        }
        ss << vec[i];
    }

    if (trailing_space) {
        ss << " ";
    }
    return ss.str();
}

/**
 * @brief Convert an std::array to a string.
 * @param[in] arr std::array of any type and size.
 * @param[in] decimal Decimal places to keep for each number in the array.
 * @param[in] trailing_space Whether to include a space after the last element.
 * @param[in] separator Character to separate between numbers.
 * @return A string with format "arr[0] arr[1] ... arr[n] ", i.e. each element
 * followed by a space, including the last one if trailing_space = true.
 */
template <typename T, size_t N>
inline std::string Arr2Str(const std::array<T, N>& arr, size_t decimal = 3,
    bool trailing_space = true, const std::string& separator = " ")
{
    std::vector<T> vec(arr.begin(), arr.end());
    return Vec2Str(vec, decimal, trailing_space, separator);
}

/**
 * @brief Convert a vector of Flexiv data structs to a string, with the elements separated by " : ".
 * @param[in] vec std::vector of ddk::JPos, ddk::Coord, ddk::DJPos, ddk::DCoord, ddk::OCoord or
 * ddk::Pose.
 * @return The converted string.
 */
template <typename T>
inline std::string StructVec2Str(const std::vector<T>& vec)
{
    std::string ret;
    for (const auto& v : vec) {
        ret += v.str() + " : ";
    }
    if (!ret.empty()) {
        ret.erase(ret.size() - 3);
    }
    return ret;
}

namespace detail {
/** True if T is any of the types U. */
template <typename T, typename... U>
inline constexpr bool kIsAnyOf = (std::is_same_v<T, U> || ...);

/** True if T is a std::array. */
template <typename T>
inline constexpr bool kIsStdArray = false;
template <typename T, size_t N>
inline constexpr bool kIsStdArray<std::array<T, N>> = true;

/** True if T is a std::vector of std::array. */
template <typename T>
inline constexpr bool kIsStdArrayVector = false;
template <typename T, size_t N>
inline constexpr bool kIsStdArrayVector<std::vector<std::array<T, N>>> = true;
} // namespace detail

/**
 * @brief Convert a ddk::FlexivDataTypes variant to a string.
 * @param[in] variant Variant to convert, e.g. a value of PrimitiveStates::names_and_values.
 * @param[in] decimal Decimal places to keep for each floating-point number in the variant.
 * @param[in] separator Character to separate between numbers in the vector.
 * @return The converted string.
 * @note The Flexiv data structs (ddk::JPos, ddk::Coord, ddk::DJPos, ddk::DCoord, ddk::OCoord and
 * ddk::Pose) are converted using their own str() function, which always keeps 2 decimal places and
 * separates the numbers by space, thus [decimal] and [separator] do not apply to them. The
 * elements of a std::vector of structs or of std::array are separated by " : ". A bool is written
 * as true or false.
 */
inline std::string FlexivTypes2Str(
    const FlexivDataTypes& variant, size_t decimal = 3, const std::string& separator = " ")
{
    return std::visit(
        [&](const auto& value) -> std::string {
            using T = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<T, bool>) {
                return value ? "true" : "false";
            } else if constexpr (std::is_same_v<T, std::vector<bool>>) {
                std::string ret;
                std::string padding;
                for (const bool v : value) {
                    ret += padding + (v ? "true" : "false");
                    padding = separator;
                }
                return ret;
            } else if constexpr (std::is_same_v<T, int> || std::is_same_v<T, double>) {
                return Vec2Str(std::vector<T> {value}, decimal, false);
            } else if constexpr (std::is_same_v<T, std::string>) {
                return value;
            } else if constexpr (detail::kIsAnyOf<T, JPos, Coord, DJPos, DCoord, OCoord, Pose>) {
                return value.str();
            } else if constexpr (detail::kIsAnyOf<T, std::vector<int>, std::vector<double>,
                                     std::vector<std::string>>) {
                return Vec2Str(value, decimal, false, separator);
            } else if constexpr (detail::kIsStdArray<T>) {
                return Arr2Str(value, decimal, false, separator);
            } else if constexpr (detail::kIsStdArrayVector<T>) {
                std::string ret;
                for (const auto& arr : value) {
                    ret += Arr2Str(arr, decimal, false, separator) + " : ";
                }
                if (!ret.empty()) {
                    ret.erase(ret.size() - 3);
                }
                return ret;
            } else if constexpr (detail::kIsAnyOf<T, std::vector<JPos>, std::vector<Coord>,
                                     std::vector<DJPos>, std::vector<DCoord>, std::vector<OCoord>,
                                     std::vector<Pose>>) {
                return StructVec2Str(value);
            } else {
                static_assert(sizeof(T) == 0, "unhandled alternative of ddk::FlexivDataTypes");
            }
        },
        variant);
}

/**
 * @brief Check if any provided strings exist in the program arguments.
 * @param[in] argc Argument count passed to main() of the program.
 * @param[in] argv Argument vector passed to main() of the program, where
 * argv[0] is the program name.
 * @param[in] ref_strings Reference strings to check against.
 * @return True if the program arguments contain one or more reference strings.
 */
inline bool ProgramArgsExistAny(int argc, char** argv, const std::vector<std::string>& ref_strings)
{
    for (int i = 0; i < argc; i++) {
        for (const auto& v : ref_strings) {
            if (v == std::string(argv[i])) {
                return true;
            }
        }
    }
    return false;
}

/**
 * @brief Check if one specific string exists in the program arguments.
 * @param[in] argc Argument count passed to main() of the program.
 * @param[in] argv Argument vector passed to main() of the program, with argv[0]
 * being the program name.
 * @param[in] ref_strings Reference string to check against.
 * @return True if the program arguments contain this specific reference string.
 */
inline bool ProgramArgsExist(int argc, char** argv, const std::string& ref_strings)
{
    return ProgramArgsExistAny(argc, argv, {ref_strings});
}

/**
 * @brief Convert the server time into format data time string.
 * @param sec_since_epoch Current seconds since epoch.
 * @param nano_sec_since_full_sec Number of nanoseconds since last full second.
 * @param format The format of target date time string.
 * @return Converted date time string.
 */
inline std::string convertToDateTimeString(int sec_since_epoch, int nano_sec_since_full_sec,
    const std::string& format = "%Y-%m-%d %H:%M:%S")
{
    // Convert sec_since_epoch to a time_point
    std::chrono::system_clock::time_point tp
        = std::chrono::system_clock::time_point(std::chrono::seconds(sec_since_epoch));

    // Convert time_point to time_t for conversion to tm structure
    std::time_t time = std::chrono::system_clock::to_time_t(tp);

    // Convert time_t to tm (local time)
    std::tm* local = std::localtime(&time);

    // Create a stringstream to format the output
    std::stringstream ss;

    // Format the time using std::put_time and the provided format
    ss << std::put_time(local, format.c_str());

    // Add nanoseconds part, if needed
    ss << "." << std::setw(9) << std::setfill('0') << nano_sec_since_full_sec;

    return ss.str();
}

} /* namespace utility */
} /* namespace ddk */
} /* namespace flexiv */

#endif /* FLEXIV_DDK_UTILITY_HPP_ */
