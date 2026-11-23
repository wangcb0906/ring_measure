#pragma once

#include <array>
#include <string_view>
#include <utility>
#include <type_traits>

#ifndef MINI_ENUM_RANGE_MIN
    #define MINI_ENUM_RANGE_MIN 0
#endif

#ifndef MINI_ENUM_RANGE_MAX
    #define MINI_ENUM_RANGE_MAX 10
#endif

static_assert(MINI_ENUM_RANGE_MAX >= MINI_ENUM_RANGE_MIN,
              "MINI_ENUM_RANGE_MAX must be greater than or equal to MINI_ENUM_RANGE_MIN");

namespace mini_enum {

namespace detail {

template <auto V>
constexpr std::string_view raw_name() noexcept {
#if defined(__clang__) || defined(__GNUC__)
    std::string_view name = __PRETTY_FUNCTION__;
    auto start = name.find("V = ") + 4;
    auto end = name.find_first_of(";]", start); // MUST use double quotes ";" and find_first_of
    name = name.substr(start, end - start);
#elif defined(_MSC_VER)
    std::string_view name = __FUNCSIG__;
    auto start = name.find("raw_name<") + 9;
    auto end = name.find_first_of('>', start); // Search forward from start
    name = name.substr(start, end - start);
#endif
    auto colon = name.find_last_of(':');
    if (colon != std::string_view::npos) {
        name.remove_prefix(colon + 1);
    }
    if (!name.empty() && (name.front() == '(' || name.front() == '-' ||
                          (name.front() >= '0' && name.front() <= '9'))) {
        return "";
    }
    return name;
}

template <typename E, std::size_t... Is>
constexpr auto make_table(std::index_sequence<Is...>) noexcept {
    return std::array<std::string_view, sizeof...(Is)>{
        raw_name<static_cast<E>(Is)>()...
    };
}

template <typename E>
inline constexpr auto enum_table_v = 
    make_table<E>(std::make_index_sequence<MINI_ENUM_RANGE_MAX>{});

constexpr bool iequals(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) return false;
    const std::size_t oft = std::abs('A' - 'a');
    for (std::size_t i = 0; i < a.size(); ++i) {
        char ca = (a[i] >= 'A' && a[i] <= 'Z') ? static_cast<char>(a[i] + oft) : a[i];
        char cb = (b[i] >= 'A' && b[i] <= 'Z') ? static_cast<char>(b[i] + oft) : b[i];
        if (ca != cb) return false;
    }
    return true;
}

} // namespace detail

/**
 * @brief Converts an enum value to its corresponding string representation.
 *
 * Looks up the enumerator's identifier name in a compile-time generated table.
 * Only values within the range `[MIN, MAX]` are supported by this overload.
 *
 * @tparam E The enumeration type (must satisfy `std::is_enum_v<E>`).
 * @param value The enum value to convert.
 * @return A `std::string_view` containing the enumerator's name, or an empty
 *         `std::string_view` (`""`) if the value is out of range or unmapped.
 */
template <typename E, std::enable_if_t<std::is_enum_v<E>, int> = 0>
constexpr std::string_view enum_name(E value) noexcept {
    constexpr auto table = detail::make_table<E>(std::make_index_sequence<MINI_ENUM_RANGE_MAX>{});
    auto idx = static_cast<std::size_t>(value);
    return idx < table.size() ? table[idx] : "";
}

/**
 * @brief Parses a string into its corresponding enum value.
 *
 * Searches the compile-time generated lookup table for an enumerator name
 * matching @p str within the configured range
 * `[MINI_ENUM_RANGE_MIN, MINI_ENUM_RANGE_MAX]`.
 *
 * @tparam E The target enumeration type (must satisfy `std::is_enum_v<E>`).
 * @param str The string representation of the enumerator to parse.
 * @param ignore_case If `true`, performs an ASCII case-insensitive comparison;
 *                    defaults to `false` (case-sensitive).
 * @return The matching enum value of type @p E.
 * @throws std::invalid_argument If @p str is empty or does not match any valid
 *                               enumerator name in range.
 */
template <typename E, std::enable_if_t<std::is_enum_v<E>, int> = 0>
constexpr E enum_cast(std::string_view str, bool ignore_case = false) {
    if (!str.empty()) {
        for (std::size_t i = 0; i < detail::enum_table_v<E>.size(); ++i) {
            bool match = ignore_case ? detail::iequals(detail::enum_table_v<E>[i], str)
                                     : (detail::enum_table_v<E>[i] == str);
            if (match) {
                return static_cast<E>(MINI_ENUM_RANGE_MIN + static_cast<int>(i));
            }
        }
    }
    using namespace std::string_literals;
    throw std::invalid_argument("Invalid enum string: "s.append(str));
}

} // namespace mini_enum