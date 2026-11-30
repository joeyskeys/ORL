#pragma once

#include <array>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/vector.h>

#include <glm/vec3.hpp>

namespace ORL::python
{
namespace nb = nanobind;

// Accepts common Python position forms without exposing glm/ORL vector types:
//   - three floats as separate positional arguments (handled by callers)
//   - sequence of three numbers: list/tuple/ndarray-like
//   - None -> origin
inline glm::vec3 vec3_from_object(const nb::object& value,
    const char* argument = "position")
{
    if (value.is_none()) {
        return glm::vec3{0.0f};
    }
    if (nb::isinstance<nb::float_>(value)
        || nb::isinstance<nb::int_>(value))
    {
        throw nb::type_error(
            (std::string{argument}
                + " needs three numbers or a 3-element sequence").c_str());
    }

    nb::object sequence = value;
    if (!nb::hasattr(sequence, "__len__") || !nb::hasattr(sequence, "__getitem__")) {
        throw nb::type_error(
            (std::string{argument}
                + " must be a sequence of three numbers").c_str());
    }
    const auto length = nb::len(sequence);
    if (length != 3) {
        throw nb::value_error(
            (std::string{argument}
                + " must contain exactly three numbers").c_str());
    }

    glm::vec3 result{};
    for (nb::ssize_t index = 0; index < 3; ++index) {
        const nb::object item = sequence[index];
        result[static_cast<int>(index)] = nb::cast<float>(item);
    }
    return result;
}

inline glm::vec3 vec3_from_args(
    const std::optional<nb::object>& position,
    const std::optional<float>& x,
    const std::optional<float>& y,
    const std::optional<float>& z,
    const char* argument = "position")
{
    const bool has_components =
        x.has_value() || y.has_value() || z.has_value();
    if (position.has_value() && has_components) {
        throw nb::value_error(
            "pass either a 3-element sequence or x/y/z, not both");
    }
    if (has_components) {
        if (!x.has_value() || !y.has_value() || !z.has_value()) {
            throw nb::value_error("x, y, and z must all be provided");
        }
        return glm::vec3{*x, *y, *z};
    }
    if (position.has_value()) {
        return vec3_from_object(*position, argument);
    }
    return glm::vec3{0.0f};
}

inline std::array<double, 3> to_python_vec3(const glm::vec3& value) {
    return {value.x, value.y, value.z};
}

} // namespace ORL::python
