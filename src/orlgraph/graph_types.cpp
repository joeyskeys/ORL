#include "graph_types.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <sstream>
#include <utility>

namespace orlgraph
{

namespace
{

LogicalType named(LogicalTypeKind kind, std::string name, std::uint32_t lanes = 0) {
    LogicalType type;
    type.kind = kind;
    type.name = std::move(name);
    type.lanes = lanes;
    return type;
}

} // namespace

LogicalType LogicalType::void_type() {
    return LogicalType{LogicalTypeKind::Void};
}

LogicalType LogicalType::boolean() {
    return LogicalType{LogicalTypeKind::Bool};
}

LogicalType LogicalType::int64() {
    return LogicalType{LogicalTypeKind::Int64};
}

LogicalType LogicalType::float64() {
    return LogicalType{LogicalTypeKind::Float64};
}

LogicalType LogicalType::string() {
    return LogicalType{LogicalTypeKind::String};
}

LogicalType LogicalType::vector() {
    return named(LogicalTypeKind::Vector, "vector", 3);
}

LogicalType LogicalType::point() {
    return named(LogicalTypeKind::Point, "point", 3);
}

LogicalType LogicalType::normal() {
    return named(LogicalTypeKind::Normal, "normal", 3);
}

LogicalType LogicalType::vec4() {
    return named(LogicalTypeKind::Vec4, "vec4", 4);
}

LogicalType LogicalType::quaternion() {
    return named(LogicalTypeKind::Quaternion, "quat", 4);
}

LogicalType LogicalType::matrix() {
    return named(LogicalTypeKind::Matrix, "matrix", 16);
}

LogicalType LogicalType::struct_type(std::string type_name) {
    return named(LogicalTypeKind::Struct, std::move(type_name));
}

LogicalType LogicalType::handle(std::string canonical_name) {
    return named(LogicalTypeKind::Handle, std::move(canonical_name));
}

LogicalType LogicalType::handle_union(std::string canonical_name,
    std::vector<std::string> accepted_handles, bool open)
{
    LogicalType type = named(LogicalTypeKind::Handle,
        std::move(canonical_name));
    std::sort(accepted_handles.begin(), accepted_handles.end());
    accepted_handles.erase(std::unique(
        accepted_handles.begin(), accepted_handles.end()),
        accepted_handles.end());
    type.accepted_handles = std::move(accepted_handles);
    type.open_handle = open;
    return type;
}

LogicalType LogicalType::array(LogicalType element_type, std::size_t count) {
    LogicalType type;
    type.kind = LogicalTypeKind::Array;
    type.extent = count;
    type.element = std::make_shared<LogicalType>(std::move(element_type));
    return type;
}

LogicalType LogicalType::buffer(LogicalType element_type) {
    LogicalType type;
    type.kind = LogicalTypeKind::Buffer;
    type.element = std::make_shared<LogicalType>(std::move(element_type));
    return type;
}

LogicalType LogicalType::from_orl_name(std::string_view type_name) {
    if (type_name == "void") {
        return void_type();
    }
    if (type_name == "bool") {
        return boolean();
    }
    if (type_name == "int" || type_name == "int64") {
        return int64();
    }
    if (type_name == "float" || type_name == "double" || type_name == "float64") {
        return float64();
    }
    if (type_name == "string") {
        return string();
    }
    if (type_name == "vector" || type_name == "vec3" || type_name == "dvec3") {
        return vector();
    }
    if (type_name == "point") {
        return point();
    }
    if (type_name == "normal") {
        return normal();
    }
    if (type_name == "vec4" || type_name == "dvec4") {
        return vec4();
    }
    if (type_name == "quat") {
        return quaternion();
    }
    if (type_name == "matrix" || type_name == "mat4" || type_name == "dmat4") {
        return matrix();
    }
    if (type_name.empty()) {
        return {};
    }
    return struct_type(std::string{type_name});
}

std::optional<LogicalType> LogicalType::from_canonical_name(
    std::string_view type_name)
{
    if (type_name == "void"
        || type_name == "bool"
        || type_name == "int64"
        || type_name == "float64"
        || type_name == "string"
        || type_name == "vector"
        || type_name == "point"
        || type_name == "normal"
        || type_name == "vec4"
        || type_name == "quat"
        || type_name == "matrix")
    {
        return from_orl_name(type_name);
    }

    constexpr std::string_view struct_prefix = "struct:";
    if (type_name.starts_with(struct_prefix)
        && type_name.size() > struct_prefix.size())
    {
        return struct_type(
            std::string{type_name.substr(struct_prefix.size())});
    }

    constexpr std::string_view handle_prefix = "handle:";
    if (type_name == "handle:any") {
        return handle_union("handle", {}, true);
    }
    if (type_name.starts_with(handle_prefix)
        && type_name.size() > handle_prefix.size())
    {
        return handle(std::string{type_name.substr(handle_prefix.size())});
    }

    constexpr std::string_view union_prefix = "handle_union:";
    if (type_name.starts_with(union_prefix)) {
        const auto open = type_name.find('<', union_prefix.size());
        if (open == std::string_view::npos
            || type_name.back() != '>'
            || open == union_prefix.size()
            || open + 2 > type_name.size())
        {
            return std::nullopt;
        }
        const auto name = type_name.substr(
            union_prefix.size(), open - union_prefix.size());
        const auto members = type_name.substr(
            open + 1, type_name.size() - open - 2);
        if (members.empty()) {
            return std::nullopt;
        }
        std::vector<std::string> accepted;
        std::size_t start = 0;
        while (start <= members.size()) {
            const auto separator = members.find('|', start);
            const auto end = separator == std::string_view::npos
                ? members.size() : separator;
            if (end == start) {
                return std::nullopt;
            }
            accepted.emplace_back(members.substr(start, end - start));
            if (separator == std::string_view::npos) {
                break;
            }
            start = separator + 1;
        }
        return handle_union(std::string{name}, std::move(accepted));
    }

    constexpr std::string_view buffer_prefix = "buffer<";
    if (type_name.starts_with(buffer_prefix)
        && type_name.back() == '>'
        && type_name.size() > buffer_prefix.size() + 1)
    {
        const auto element = from_canonical_name(type_name.substr(
            buffer_prefix.size(), type_name.size() - buffer_prefix.size() - 1));
        return element.has_value()
            ? std::optional<LogicalType>{buffer(std::move(*element))}
            : std::nullopt;
    }

    constexpr std::string_view array_prefix = "array[";
    if (type_name.starts_with(array_prefix)) {
        const auto close = type_name.find(']', array_prefix.size());
        if (close == std::string_view::npos
            || close + 2 > type_name.size()
            || type_name[close + 1] != '<'
            || type_name.back() != '>')
        {
            return std::nullopt;
        }
        std::size_t extent = 0;
        const auto extent_text = type_name.substr(
            array_prefix.size(), close - array_prefix.size());
        const auto parsed = std::from_chars(
            extent_text.data(), extent_text.data() + extent_text.size(),
            extent);
        if (parsed.ec != std::errc{} || parsed.ptr
            != extent_text.data() + extent_text.size())
        {
            return std::nullopt;
        }
        const auto element = from_canonical_name(type_name.substr(
            close + 2, type_name.size() - close - 3));
        return element.has_value()
            ? std::optional<LogicalType>{array(std::move(*element), extent)}
            : std::nullopt;
    }

    return std::nullopt;
}

bool LogicalType::is_scalar() const {
    return kind == LogicalTypeKind::Bool
        || kind == LogicalTypeKind::Int64
        || kind == LogicalTypeKind::Float64
        || kind == LogicalTypeKind::String
        || kind == LogicalTypeKind::Handle;
}

bool LogicalType::is_sequence() const {
    return kind == LogicalTypeKind::Array || kind == LogicalTypeKind::Buffer;
}

std::string LogicalType::canonical_name() const {
    switch (kind) {
    case LogicalTypeKind::Void: return "void";
    case LogicalTypeKind::Bool: return "bool";
    case LogicalTypeKind::Int64: return "int64";
    case LogicalTypeKind::Float64: return "float64";
    case LogicalTypeKind::String: return "string";
    case LogicalTypeKind::Vector: return "vector";
    case LogicalTypeKind::Point: return "point";
    case LogicalTypeKind::Normal: return "normal";
    case LogicalTypeKind::Vec4: return "vec4";
    case LogicalTypeKind::Quaternion: return "quat";
    case LogicalTypeKind::Matrix: return "matrix";
    case LogicalTypeKind::Struct: return "struct:" + name;
    case LogicalTypeKind::Array:
        return "array[" + std::to_string(extent) + "]<"
            + (element == nullptr ? "unknown" : element->canonical_name()) + ">";
    case LogicalTypeKind::Buffer:
        return "buffer<" + (element == nullptr ? "unknown" : element->canonical_name()) + ">";
    case LogicalTypeKind::Unknown:
        return "unknown";
    case LogicalTypeKind::Handle:
        if (open_handle) {
            return "handle:any";
        }
        if (!accepted_handles.empty()) {
            std::string result = "handle_union:" + name + "<";
            for (std::size_t index = 0;
                 index < accepted_handles.size(); ++index)
            {
                if (index != 0) {
                    result += "|";
                }
                result += accepted_handles[index];
            }
            return result + ">";
        }
        return "handle:" + name;
    }
    return "unknown";
}

bool operator==(const LogicalType& left, const LogicalType& right) {
    if (left.kind != right.kind
        || left.name != right.name
        || left.lanes != right.lanes
        || left.extent != right.extent
        || left.accepted_handles != right.accepted_handles
        || left.open_handle != right.open_handle)
    {
        return false;
    }
    if (left.element == nullptr || right.element == nullptr) {
        return left.element == nullptr && right.element == nullptr;
    }
    return *left.element == *right.element;
}

bool is_assignable(const LogicalType& source, const LogicalType& destination) {
    if (source.kind == LogicalTypeKind::Buffer
        && destination.kind == LogicalTypeKind::Buffer
        && source.element != nullptr
        && destination.element != nullptr
        && source.element->is_handle()
        && destination.element->is_handle())
    {
        return is_assignable(*source.element, *destination.element);
    }
    if (!source.is_handle() || !destination.is_handle()) {
        return source == destination;
    }
    if (destination.open_handle) {
        return true;
    }
    if (source.open_handle) {
        return false;
    }
    if (destination.accepted_handles.empty()) {
        return source.accepted_handles.empty()
            && source.name == destination.name;
    }
    if (source.accepted_handles.empty()) {
        return std::find(destination.accepted_handles.begin(),
            destination.accepted_handles.end(), source.name)
            != destination.accepted_handles.end();
    }
    return std::includes(
        destination.accepted_handles.begin(),
        destination.accepted_handles.end(),
        source.accepted_handles.begin(),
        source.accepted_handles.end());
}

bool is_valid_handle_name(std::string_view canonical_name) {
    if (canonical_name.empty()
        || canonical_name.find("::") == std::string_view::npos)
    {
        return false;
    }
    std::size_t segment_start = 0;
    while (segment_start < canonical_name.size()) {
        const std::size_t separator = canonical_name.find(
            "::", segment_start);
        const std::size_t segment_end = separator == std::string_view::npos
            ? canonical_name.size() : separator;
        if (segment_end == segment_start) {
            return false;
        }
        for (std::size_t index = segment_start;
             index < segment_end; ++index)
        {
            const unsigned char character =
                static_cast<unsigned char>(canonical_name[index]);
            if (std::isspace(character) != 0
                || std::iscntrl(character) != 0)
            {
                return false;
            }
        }
        if (separator == std::string_view::npos) {
            break;
        }
        segment_start = separator + 2;
    }
    return segment_start < canonical_name.size();
}

bool contains_handle(const LogicalType& type) {
    return type.is_handle()
        || (type.element != nullptr && contains_handle(*type.element));
}

bool is_exact_handle_buffer(const LogicalType& type) {
    return type.kind == LogicalTypeKind::Buffer
        && type.element != nullptr
        && type.element->kind == LogicalTypeKind::Handle
        && !type.element->open_handle
        && type.element->accepted_handles.empty()
        && is_valid_handle_name(type.element->name);
}

bool is_handle_buffer(const LogicalType& type) {
    if (is_exact_handle_buffer(type)) {
        return true;
    }
    return type.kind == LogicalTypeKind::Buffer
        && type.element != nullptr
        && type.element->kind == LogicalTypeKind::Handle
        && !type.element->open_handle
        && !type.element->accepted_handles.empty()
        && is_valid_handle_name(type.element->name);
}

Domain Domain::constant() {
    return Domain{DomainKind::Constant, {}};
}

Domain Domain::rig() {
    return Domain{DomainKind::Rig, {}};
}

Domain Domain::joint() {
    return Domain{DomainKind::Joint, {}};
}

Domain Domain::vertex() {
    return Domain{DomainKind::Vertex, {}};
}

Domain Domain::edge() {
    return Domain{DomainKind::Edge, {}};
}

Domain Domain::face() {
    return Domain{DomainKind::Face, {}};
}

Domain Domain::instance() {
    return Domain{DomainKind::Instance, {}};
}

Domain Domain::buffer() {
    return Domain{DomainKind::Buffer, {}};
}

Domain Domain::custom(std::string domain_name) {
    return Domain{DomainKind::Custom, std::move(domain_name)};
}

std::optional<Domain> Domain::from_canonical_name(
    std::string_view domain_name)
{
    if (domain_name == "constant") {
        return constant();
    }
    if (domain_name == "rig") {
        return rig();
    }
    if (domain_name == "joint") {
        return joint();
    }
    if (domain_name == "vertex") {
        return vertex();
    }
    if (domain_name == "edge") {
        return edge();
    }
    if (domain_name == "face") {
        return face();
    }
    if (domain_name == "instance") {
        return instance();
    }
    if (domain_name == "buffer") {
        return buffer();
    }
    constexpr std::string_view prefix = "custom:";
    if (domain_name.starts_with(prefix)
        && domain_name.size() > prefix.size())
    {
        return custom(std::string{domain_name.substr(prefix.size())});
    }
    return std::nullopt;
}

std::string Domain::canonical_name() const {
    switch (kind) {
    case DomainKind::Constant: return "constant";
    case DomainKind::Rig: return "rig";
    case DomainKind::Joint: return "joint";
    case DomainKind::Vertex: return "vertex";
    case DomainKind::Edge: return "edge";
    case DomainKind::Face: return "face";
    case DomainKind::Instance: return "instance";
    case DomainKind::Buffer: return "buffer";
    case DomainKind::Custom: return "custom:" + name;
    }
    return "constant";
}

ShapeDimension ShapeDimension::value(std::uint64_t dimension) {
    ShapeDimension result;
    result.kind = ShapeDimensionKind::Constant;
    result.constant = dimension;
    return result;
}

ShapeDimension ShapeDimension::symbol_ref(std::string symbol_name) {
    ShapeDimension result;
    result.kind = ShapeDimensionKind::Symbol;
    result.symbol = std::move(symbol_name);
    return result;
}

std::string ShapeDimension::canonical_name() const {
    return kind == ShapeDimensionKind::Constant
        ? std::to_string(constant)
        : symbol;
}

Shape Shape::scalar() {
    return {};
}

Shape Shape::one(std::string symbol) {
    Shape shape;
    shape.dimensions.push_back(ShapeDimension::symbol_ref(std::move(symbol)));
    return shape;
}

std::optional<Shape> Shape::from_canonical_name(
    std::string_view shape_name)
{
    if (shape_name == "scalar") {
        return scalar();
    }
    if (shape_name.empty()) {
        return std::nullopt;
    }

    Shape result;
    std::size_t start = 0;
    while (start <= shape_name.size()) {
        const auto separator = shape_name.find('x', start);
        const auto end = separator == std::string_view::npos
            ? shape_name.size() : separator;
        if (end == start) {
            return std::nullopt;
        }
        const auto dimension = shape_name.substr(start, end - start);
        std::uint64_t constant = 0;
        const auto parsed = std::from_chars(
            dimension.data(), dimension.data() + dimension.size(), constant);
        if (parsed.ec == std::errc{}
            && parsed.ptr == dimension.data() + dimension.size())
        {
            result.dimensions.push_back(ShapeDimension::value(constant));
        } else {
            result.dimensions.push_back(
                ShapeDimension::symbol_ref(std::string{dimension}));
        }
        if (separator == std::string_view::npos) {
            break;
        }
        start = separator + 1;
    }
    return result;
}

std::string Shape::canonical_name() const {
    if (dimensions.empty()) {
        return "scalar";
    }
    std::ostringstream stream;
    for (std::size_t index = 0; index < dimensions.size(); ++index) {
        if (index != 0) {
            stream << "x";
        }
        stream << dimensions[index].canonical_name();
    }
    return stream.str();
}

} // namespace orlgraph
