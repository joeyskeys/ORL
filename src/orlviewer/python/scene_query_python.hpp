#pragma once

#include <nanobind/nanobind.h>

#include "../core/scene_query.hpp"

namespace ORL::python
{

nanobind::object query_value_to_python(
    const viewer_core::QueryValue& value);

} // namespace ORL::python
