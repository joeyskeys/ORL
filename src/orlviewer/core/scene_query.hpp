#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "authoring_document.hpp"
#include "mesh_geometry_provider.hpp"

namespace ORL::viewer_core
{

inline constexpr std::uint32_t kSceneQuerySchemaVersion = 3;

// QueryValue is the renderer/Python/wire-neutral representation of the
// canonical query schema. It intentionally contains only Python/JSON-like
// values, so every client surface can serialize the same DTOs without
// leaking Qt, vkkk, RapidJSON, or nanobind into the shared core.
struct QueryValue {
    using Array = std::vector<QueryValue>;
    using Object = std::map<std::string, QueryValue>;
    using Storage = std::variant<
        std::monostate,
        bool,
        std::int64_t,
        std::uint64_t,
        double,
        std::string,
        Array,
        Object>;

    Storage value;

    QueryValue() = default;
    QueryValue(std::nullptr_t) : value(std::monostate{}) {}
    QueryValue(bool value_) : value(value_) {}
    QueryValue(std::int64_t value_) : value(value_) {}
    QueryValue(std::uint64_t value_) : value(value_) {}
    QueryValue(double value_) : value(value_) {}
    QueryValue(std::string value_) : value(std::move(value_)) {}
    QueryValue(const char* value_) : value(std::string{value_}) {}
    QueryValue(Array value_) : value(std::move(value_)) {}
    QueryValue(Object value_) : value(std::move(value_)) {}
};

struct SceneQueryOptions {
    // Mesh vertex/index arrays, skin weights, and deformer bind buffers are
    // intentionally omitted by default. Metadata and counts are always
    // available. This prevents an accidental scene query from copying large
    // buffers through the live bridge or embedded interpreter.
    bool include_data = false;
};

struct QueryVec3 {
    std::array<double, 3> values{0.0, 0.0, 0.0};
};

struct QueryVec4 {
    std::array<double, 4> values{0.0, 0.0, 0.0, 1.0};
};

// Matrices are normalized to row-major order at this boundary. The first
// four values are row 0, the next four are row 1, and so on. Adapters expose
// them as nested 4x4 lists rather than an ambiguous flat GLM layout.
struct QueryMatrix {
    std::array<double, 16> values{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0};
};

struct QueryFrame {
    std::uint32_t flag = 0;
    bool right_handed = true;
};

struct QueryRef {
    std::uint64_t id = 0;
    std::string name;
    std::string kind;
};

struct QueryBufferInfo {
    std::string element_type;
    std::size_t count = 0;
    std::size_t stride = 0;
    bool data_included = false;
};

struct QueryJointPayload {
    QueryVec3 local_translation;
    QueryVec4 local_rotation;
    QueryVec3 local_scale{{1.0, 1.0, 1.0}};
    QueryMatrix local_matrix;
    QueryMatrix world_matrix;
    QueryVec3 world_translation;
    std::int64_t packed_index = -1;
    std::optional<QueryRef> parent;
};

struct QueryLocatorPayload {
    QueryMatrix world_matrix;
    QueryVec3 world_translation;
    std::optional<QueryRef> default_controller;
};

struct QueryControllerAttachment {
    QueryRef controller;
    QueryRef target;
    // Joint target-local setup offset. Locator attachments expose identity
    // because the locator itself is the controller's canonical transform.
    QueryMatrix offset;
    bool input_drives_target = false;
    bool is_default = false;
};

struct QueryControllerPayload {
    QueryMatrix setup_matrix;
    QueryMatrix input_matrix;
    QueryMatrix effective_world_matrix;
    QueryVec3 world_translation;
    std::string shape;
    std::optional<QueryControllerAttachment> attachment;
};

struct QueryConstraintPayload {
    std::string type;
    std::optional<QueryRef> root;
    std::optional<QueryRef> mid;
    std::optional<QueryRef> end;
    std::optional<QueryRef> target;
    std::optional<QueryRef> pole;
    bool bound = false;
};

struct QueryWeightValue {
    double weight = 0.0;
    std::optional<QueryRef> joint;
};

struct QueryWeightPayload {
    std::size_t weight_count = 0;
    QueryBufferInfo weights;
    std::vector<QueryWeightValue> values;
};

struct QueryDeformerPayload {
    std::string type;
    std::string mesh_name;
    QueryBufferInfo bind_positions;
    QueryBufferInfo inverse_binds;
    QueryMatrix bind_model;
    bool bound = false;
    std::vector<QueryVec3> bind_position_values;
    std::vector<QueryMatrix> inverse_bind_values;
};

struct QueryTransformParent {
    QueryRef child;
    std::optional<QueryRef> parent;
    std::string parent_kind;
    QueryMatrix local_offset;
    bool inherit_translation = true;
    bool inherit_rotation = true;
    bool inherit_scale = true;
    bool enabled = true;
};

struct QueryComponent {
    std::uint64_t id = 0;
    std::string name;
    std::string kind;
    bool selected = false;

    // Legacy/live compatibility fields. For joints, locators, and
    // controllers this is the resolved world/effective translation. Other
    // kinds retain [0, 0, 0] with translation_available=false.
    QueryVec3 translation;
    bool translation_available = false;
    std::optional<QueryRef> parent;

    std::optional<QueryJointPayload> joint;
    std::optional<QueryLocatorPayload> locator;
    std::optional<QueryControllerPayload> controller;
    std::optional<QueryConstraintPayload> constraint;
    bool curve_payload = false;
    std::optional<QueryWeightPayload> weight;
    std::optional<QueryDeformerPayload> deformer;
    std::optional<QueryTransformParent> transform_parent;
};

struct QueryRole {
    std::string name;
    QueryRef component;
};

struct QuerySceneMesh {
    std::string name;
    std::string source_path;
    QueryMatrix model;
    std::size_t vertex_count = 0;
    std::size_t index_count = 0;
    bool data_included = false;
    bool geometry_unavailable = false;
    std::vector<QueryVec3> positions;
    std::vector<std::uint32_t> indices;
};

struct QuerySceneObject {
    std::uint64_t id = 0;
    std::string name;
    std::string mesh_name;
    bool solver_participates = true;
    QueryMatrix model;
    QueryMatrix authored_model;
    QueryMatrix evaluated_model;
    std::optional<QueryTransformParent> parent;
};

struct QueryGraphEndpoint {
    std::string kind;
    std::string owner;
    std::string port;
};

struct QueryGraphPort {
    std::string id;
    std::string name;
    std::string direction;
    std::string cardinality;
    std::string type;
    std::string domain;
    std::string shape;
    std::string access;
    bool required = true;
    std::optional<QueryValue> default_value;
    std::string binding;
    std::string semantic;
    std::string coordinate_space;
};

struct QueryGraphParameter {
    std::string id;
    std::string name;
    std::string type;
    bool compile_time = false;
    std::optional<QueryValue> default_value;
    std::string semantic;
};

struct QueryGraphDefinition {
    std::string id;
    std::string qualified_name;
    bool hidden = false;
    std::vector<std::string> stages;
    std::uint32_t version_major = 1;
    std::uint32_t version_minor = 0;
    std::uint32_t version_patch = 0;
    std::vector<QueryGraphPort> inputs;
    std::vector<QueryGraphPort> outputs;
    std::vector<QueryGraphParameter> parameters;
    std::vector<std::string> capabilities;
    std::string operation;
    bool pure = true;
    bool stateful = false;
};

struct QueryGraphParameterMapping {
    std::string parameter;
    std::string source_kind;
    QueryGraphEndpoint source;
    std::optional<QueryValue> constant;
    std::string resource_attribute;
    std::string conversion;
    bool compile_time = false;
};

struct QueryGraphNode {
    std::string id;
    std::string definition;
    std::string name;
    std::map<std::string, QueryValue> parameter_values;
    std::vector<QueryGraphParameterMapping> parameter_mappings;
    std::optional<std::int64_t> execution_order;
};

struct QueryGraphConnection {
    QueryGraphEndpoint source;
    QueryGraphEndpoint destination;
    std::string conversion;
    std::string shape;
    bool feedback = false;
    bool sequence = false;
};

struct QueryGraphResource {
    std::string id;
    std::string name;
    std::string type;
    std::string domain;
    std::string shape;
    std::string access;
    bool observable = false;
    std::string binding;
};

struct QueryGraph {
    std::string stage;
    std::string module_id;
    std::uint32_t version_major = 1;
    std::uint32_t version_minor = 0;
    std::uint32_t version_patch = 0;
    std::string language_version;
    std::string logical_abi_version;
    std::vector<QueryGraphNode> nodes;
    std::vector<QueryGraphPort> inputs;
    std::vector<QueryGraphPort> outputs;
    std::vector<QueryGraphResource> resources;
    std::vector<QueryGraphConnection> connections;
};

struct QueryInputMapping {
    std::string graph_input_id;
    std::string graph_binding;
    std::string scene_input_id;
};

struct SceneQuerySnapshot {
    std::uint32_t schema_version = kSceneQuerySchemaVersion;
    std::string backend = "cpu";
    std::uint64_t epoch = 1;
    std::uint64_t revision = 1;
    std::uint64_t document_revision = 1;
    std::uint64_t topology_revision = 1;
    std::uint64_t relation_revision = 1;
    std::uint64_t selection_revision = 1;
    std::uint64_t graph_revision = 1;
    std::uint64_t scene_revision = 1;
    std::uint64_t scene_pose_revision = 1;
    QueryFrame coordinate_frame;
    std::vector<QueryComponent> components;
    std::vector<QueryRef> selection;
    std::vector<QueryRole> roles;
    std::vector<QueryTransformParent> transform_parents;
    std::vector<QuerySceneMesh> scene_meshes;
    std::vector<QuerySceneObject> scene_objects;
    std::vector<QueryControllerAttachment> controller_attachments;
    std::vector<QueryGraph> graphs;
    std::vector<QueryInputMapping> input_mappings;
};

SceneQuerySnapshot build_scene_snapshot(
    const AuthoringDocument& document,
    std::string backend = "cpu",
    std::uint64_t epoch = 1,
    std::uint64_t revision = 1,
    SceneQueryOptions options = {},
    MeshGeometryProvider* geometry = nullptr);

std::optional<QueryComponent> find_component_query(
    const SceneQuerySnapshot& snapshot,
    std::string_view selector);

QueryValue to_query_value(const SceneQuerySnapshot& snapshot);
QueryValue to_query_value(const QueryComponent& component);
QueryValue to_query_value(const QueryRef& ref);
QueryValue to_query_value(const QueryRole& role);
QueryValue to_query_value(const QuerySceneMesh& mesh);
QueryValue to_query_value(const QuerySceneObject& object);
QueryValue to_query_value(const QueryGraph& graph);
QueryValue to_query_value(const QueryGraphDefinition& definition);
QueryValue to_query_value(const QueryInputMapping& mapping);
QueryValue to_session_info_value(const SceneQuerySnapshot& snapshot);

std::vector<QueryGraphDefinition> query_graph_definitions(
    const orlgraph::NodeRegistry& registry,
    std::string_view stage = {},
    bool include_hidden = false);

} // namespace ORL::viewer_core
