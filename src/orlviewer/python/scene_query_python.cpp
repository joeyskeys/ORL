#include "scene_query_python.hpp"

#include <cstdint>
#include <type_traits>
#include <utility>

namespace ORL::python
{
namespace
{

namespace nb = nanobind;

nb::object convert(const viewer_core::QueryValue& value) {
    return std::visit(
        [](const auto& current) -> nb::object {
            using ValueType = std::decay_t<decltype(current)>;
            if constexpr (std::is_same_v<ValueType, std::monostate>) {
                return nb::none();
            } else if constexpr (std::is_same_v<ValueType, bool>) {
                return nb::bool_(current);
            } else if constexpr (std::is_same_v<ValueType, std::int64_t>) {
                return nb::int_(current);
            } else if constexpr (std::is_same_v<ValueType, std::uint64_t>) {
                return nb::int_(current);
            } else if constexpr (std::is_same_v<ValueType, double>) {
                return nb::float_(current);
            } else if constexpr (std::is_same_v<ValueType, std::string>) {
                return nb::str(current.c_str());
            } else if constexpr (
                std::is_same_v<ValueType, viewer_core::QueryValue::Array>)
            {
                nb::list result;
                for (const auto& item : current) {
                    result.append(convert(item));
                }
                return std::move(result);
            } else if constexpr (
                std::is_same_v<ValueType, viewer_core::QueryValue::Object>)
            {
                nb::dict result;
                for (const auto& [key, item] : current) {
                    result[nb::str(key.c_str())] = convert(item);
                }
                return std::move(result);
            } else {
                return nb::none();
            }
        },
        value.value);
}

} // namespace

nanobind::object query_value_to_python(
    const viewer_core::QueryValue& value)
{
    return convert(value);
}

} // namespace ORL::python
