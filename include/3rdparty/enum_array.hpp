#pragma once
#include <array>

namespace RingMeasure {
    // Primary template: defaults to false
    template <typename T, typename = void>
    struct has_num : std::false_type {};
    
    // Specialization: succeeds only if T::NUM is a valid expression
    template <typename T>
    struct has_num<T, std::void_t<decltype(T::NUM)>> : std::true_type {};
    
    template <typename T>
    inline constexpr bool has_num_v = has_num<T>::value;
    
    /**
     * @struct  EnumArray
     * @brief   std::array wrapper that supports indexing via `enum` keys.
     * @details Inherits from `std::array<T, N>` to preserve all features, 
     *              and standard container traits while overloading `operator[]`
     *              with zero runtime overhead.
     * @tparam  Enum Scoped enumeration type used as the index key. Must define 
     *          a trailing `NUM` enumerator if the default size parameter is used.
     * @tparam  T The element type stored in the array.
     * @tparam  N The number of elements in the array (static_cast<std::size_t>(NUM)).
     * @note    Enumerators must be contiguous and zero-based (0, 1, ..., NUM-1).
     */
    template <typename Enum, typename T, std::size_t N = static_cast<std::size_t>(Enum::NUM)>
    struct EnumArray : std::array<T, N> {
        static_assert(has_num_v<Enum> || N != 0,
                      "Enum must define a 'NUM' enumerator (or specify size N explicitly).");
        constexpr T& operator[](Enum e) noexcept {
            return std::array<T, N>::operator[](static_cast<size_t>(e));
        }
        constexpr T& operator[](size_t idx) noexcept {
            return std::array<T, N>::operator[](idx);
        }
        constexpr const T& operator[](Enum e) const noexcept {
            return std::array<T, N>::operator[](static_cast<size_t>(e));
        }
        constexpr const T& operator[](size_t idx) const noexcept {
            return std::array<T, N>::operator[](idx);
        }
    };
}