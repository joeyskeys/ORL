#include "graph_resources.hpp"

#include "handle_registry.hpp"
#include "orl_graph_import.h"

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <iterator>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

namespace orlrig
{

using orlgraph::StableId;

namespace
{

std::string scene_binding(std::string_view prefix,
    std::string_view name, std::string_view suffix)
{
    std::string result{prefix};
    if (!name.empty()) {
        result += ".";
        result += name;
    }
    if (!suffix.empty()) {
        result += ".";
        result += suffix;
    }
    return result;
}

orlgraph::Port buffer_port(std::string id, std::string name,
    orlgraph::LogicalType element, orlgraph::PortDirection direction,
    orlgraph::Domain domain = orlgraph::Domain::buffer(), bool required = true)
{
    orlgraph::Port port;
    port.id = orlgraph::StableId{std::move(id)};
    port.name = std::move(name);
    port.direction = direction;
    port.cardinality = orlgraph::PortCardinality::Buffer;
    port.type = orlgraph::LogicalType::buffer(std::move(element));
    port.domain = domain;
    port.shape = orlgraph::Shape::one("vertex_count");
    port.required = required;
    return port;
}

orlgraph::NodeDefinition make_capture_definition(
    const RigGraphResourceIds& resources)
{
    orlgraph::NodeDefinition definition;
    definition.id = orlgraph::StableId{"orlrig.deformer.lbs.capture_bind"};
    definition.qualified_name = "orlrig.deformer.lbs.capture_bind";
    definition.allowed_stages = orlgraph::GraphStageMask::Deformer;
    definition.implementation.kind = orlgraph::ImplementationKind::Runtime;
    definition.implementation.runtime_name = definition.qualified_name;
    definition.operation = "deformer.capture";
    definition.capabilities = {"deformer", "capture_bind", "cpu", "cuda"};
    definition.outputs.push_back(buffer_port(
        "inverse_binds", "inverse_binds", orlgraph::LogicalType::matrix(),
        orlgraph::PortDirection::Output, orlgraph::Domain::buffer(), false));
    definition.outputs.front().shape = orlgraph::Shape::one("joint_count");
    definition.effects = {
        {resources.joints, orlgraph::AccessMode::Read, false},
        {resources.inverse_binds, orlgraph::AccessMode::Write, true},
    };
    definition.pure = false;
    definition.inline_policy = orlgraph::InlinePolicy::Never;
    return definition;
}

orlgraph::NodeDefinition make_deform_definition(
    const RigGraphResourceIds& resources)
{
    orlgraph::NodeDefinition definition;
    definition.id = orlgraph::StableId{"orlrig.deformer.lbs.evaluate"};
    definition.qualified_name = "orlrig.deformer.lbs.evaluate";
    definition.allowed_stages = orlgraph::GraphStageMask::Deformer;
    definition.implementation.kind = orlgraph::ImplementationKind::Runtime;
    definition.implementation.runtime_name = definition.qualified_name;
    definition.operation = "deformer";
    definition.capabilities = {"deformer", "position", "cpu", "cuda"};
    definition.inputs = {
        buffer_port("bind_positions", "bind_positions",
            orlgraph::LogicalType::point(), orlgraph::PortDirection::Input),
        buffer_port("inverse_binds", "inverse_binds",
            orlgraph::LogicalType::matrix(), orlgraph::PortDirection::Input),
        buffer_port("weights", "weights", orlgraph::LogicalType::struct_type("Weight"),
            orlgraph::PortDirection::Input),
    };
    definition.outputs.push_back(buffer_port(
        "posed_positions", "posed_positions", orlgraph::LogicalType::point(),
        orlgraph::PortDirection::Output, orlgraph::Domain::buffer(), false));
    definition.inputs[1].shape = orlgraph::Shape::one("joint_count");
    definition.inputs[2].shape = orlgraph::Shape::one("weight_count");
    definition.effects = {
        {resources.bind_positions, orlgraph::AccessMode::Read, false},
        {resources.joints, orlgraph::AccessMode::Read, false},
        {resources.inverse_binds, orlgraph::AccessMode::Read, false},
        {resources.weights, orlgraph::AccessMode::Read, false},
        {resources.posed_positions, orlgraph::AccessMode::Write, true},
    };
    definition.pure = false;
    definition.inline_policy = orlgraph::InlinePolicy::Never;
    return definition;
}

orlgraph::NodeDefinition make_computed_joints_definition() {
    const std::string qualified_name{kComputedJointsNodeDefinition};
    orlgraph::NodeDefinition definition;
    definition.id = orlgraph::StableId{qualified_name};
    definition.qualified_name = qualified_name;
    definition.allowed_stages = orlgraph::GraphStageMask::Deformer;
    definition.implementation.kind = orlgraph::ImplementationKind::Runtime;
    definition.implementation.runtime_name = qualified_name;
    definition.operation = "computed_joints";
    definition.capabilities = {"stage", "cpu", "cuda"};
    definition.pure = false;
    definition.inline_policy = orlgraph::InlinePolicy::Never;

    auto joints = buffer_port(
        "joints", "joints",
        orlgraph::LogicalType::struct_type("Joint"),
        orlgraph::PortDirection::Output,
        orlgraph::Domain::joint(), false);
    joints.shape = orlgraph::Shape::one("joint_count");
    joints.semantic = "joints";
    definition.outputs.push_back(std::move(joints));
    return definition;
}

orlgraph::Port stdlib_buffer_port(std::string id,
    orlgraph::LogicalType element, std::string shape)
{
    orlgraph::Port port = buffer_port(id, id, std::move(element),
        orlgraph::PortDirection::Input);
    port.shape = orlgraph::Shape::one(std::move(shape));
    port.semantic = port.name;
    if (port.name == "joints") {
        port.domain = orlgraph::Domain::joint();
    }
    return port;
}

orlgraph::Port stdlib_scalar_port(std::string name, orlgraph::LogicalType type) {
    orlgraph::Port port;
    port.id = orlgraph::StableId{name};
    port.name = std::move(name);
    port.direction = orlgraph::PortDirection::Input;
    port.cardinality = orlgraph::PortCardinality::Scalar;
    port.type = std::move(type);
    port.domain = orlgraph::Domain::constant();
    port.shape = orlgraph::Shape::scalar();
    port.semantic = port.name;
    return port;
}

orlgraph::Port stdlib_status_port() {
    auto port = stdlib_scalar_port("status", orlgraph::LogicalType::int64());
    port.direction = orlgraph::PortDirection::Output;
    port.required = false;
    port.semantic = "status";
    return port;
}

orlgraph::NodeDefinition make_typed_find_definition(
    std::string element, std::string canonical_handle,
    std::string semantic)
{
    const std::string qualified_name = "orlrig.input.find_" + element;
    orlgraph::NodeDefinition definition;
    definition.id = orlgraph::StableId{qualified_name};
    definition.qualified_name = qualified_name;
    definition.allowed_stages = orlgraph::GraphStageMask::All;
    definition.implementation.kind = orlgraph::ImplementationKind::Runtime;
    definition.implementation.runtime_name = qualified_name;
    definition.parameters.push_back({
        orlgraph::StableId{"name"}, "name",
        orlgraph::LogicalType::string(), true, std::nullopt,
        "scene.element_name"});
    auto handle = stdlib_scalar_port(
        "handle", orlgraph::LogicalType::handle(
            std::move(canonical_handle)));
    handle.direction = orlgraph::PortDirection::Output;
    handle.required = false;
    handle.semantic = std::move(semantic);
    definition.outputs.push_back(std::move(handle));
    definition.capabilities = {"runtime", "scene", "handle"};
    definition.operation = "input";
    definition.pure = false;
    definition.inline_policy = orlgraph::InlinePolicy::Never;
    return definition;
}

orlgraph::NodeDefinition make_joint_name_collection_definition()
{
    const std::string qualified_name =
        "orlrig.input.find_joints_by_name";
    orlgraph::NodeDefinition definition;
    definition.id = orlgraph::StableId{qualified_name};
    definition.qualified_name = qualified_name;
    definition.allowed_stages = orlgraph::GraphStageMask::All;
    definition.implementation.kind = orlgraph::ImplementationKind::Runtime;
    definition.implementation.runtime_name = qualified_name;
    definition.parameters.push_back({
        orlgraph::StableId{"name_regex"}, "name_regex",
        orlgraph::LogicalType::string(), true, std::nullopt,
        "scene.joint.name_regex"});

    auto joints = buffer_port(
        "joints", "joints",
        orlgraph::LogicalType::handle("orlrig::joint_handle"),
        orlgraph::PortDirection::Output,
        orlgraph::Domain::joint(), false);
    joints.shape = orlgraph::Shape::one("joint_handle_count");
    joints.semantic = "scene.joint.handles";
    definition.outputs.push_back(std::move(joints));
    auto count = stdlib_scalar_port(
        "count", orlgraph::LogicalType::int64());
    count.direction = orlgraph::PortDirection::Output;
    count.required = false;
    count.semantic = "scene.joint.handle_count";
    definition.outputs.push_back(std::move(count));
    definition.capabilities = {"runtime", "scene", "handle", "buffer"};
    definition.operation = "input";
    definition.pure = false;
    definition.inline_policy = orlgraph::InlinePolicy::Never;
    return definition;
}

orlgraph::NodeDefinition make_mesh_find_definition() {
    const std::string qualified_name = "orlrig.input.find_mesh";
    orlgraph::NodeDefinition definition;
    definition.id = orlgraph::StableId{qualified_name};
    definition.qualified_name = qualified_name;
    definition.allowed_stages = orlgraph::GraphStageMask::All;
    definition.implementation.kind = orlgraph::ImplementationKind::Runtime;
    definition.implementation.runtime_name = qualified_name;
    definition.parameters.push_back({
        orlgraph::StableId{"name"}, "name",
        orlgraph::LogicalType::string(), true, std::nullopt,
        "scene.element_name"});
    auto handle = stdlib_scalar_port("handle", orlgraph::LogicalType::int64());
    handle.direction = orlgraph::PortDirection::Output;
    handle.required = false;
    handle.semantic = "scene.mesh.handle";
    definition.outputs.push_back(std::move(handle));
    definition.capabilities = {"runtime", "scene"};
    definition.operation = "input";
    definition.pure = false;
    definition.inline_policy = orlgraph::InlinePolicy::Never;
    return definition;
}

orlgraph::NodeDefinition make_static_value_definition(
    std::string short_name, orlgraph::LogicalType type,
    std::vector<double> default_lanes)
{
    const std::string qualified_name = "orlrig.input." + short_name;
    orlgraph::NodeDefinition definition;
    definition.id = orlgraph::StableId{qualified_name};
    definition.qualified_name = qualified_name;
    definition.allowed_stages = orlgraph::GraphStageMask::All;
    definition.implementation.kind = orlgraph::ImplementationKind::Builtin;
    definition.parameters.push_back({
        orlgraph::StableId{"value"}, "value", type, true,
        orlgraph::ConstantValue{type, std::move(default_lanes)},
        "static.value"});
    auto value = stdlib_scalar_port("value", std::move(type));
    value.direction = orlgraph::PortDirection::Output;
    value.required = false;
    value.semantic = "static.value";
    definition.outputs.push_back(std::move(value));
    definition.capabilities = {"builtin", "input", "static"};
    definition.operation = "static_value";
    definition.pure = true;
    definition.inline_policy = orlgraph::InlinePolicy::Always;
    return definition;
}

std::vector<orlgraph::NodeDefinition> make_input_definitions() {
    return {
        make_typed_find_definition("joint",
            "orlrig::joint_handle",
            std::string{kSceneJointHandleSemantic}),
        make_typed_find_definition("locator",
            "orlrig::locator_handle",
            std::string{kSceneLocatorHandleSemantic}),
        make_typed_find_definition("mesh_handle",
            "orlrig::mesh_handle",
            std::string{kSceneMeshHandleSemantic}),
        make_joint_name_collection_definition(),
        make_mesh_find_definition(),
        make_static_value_definition("matrix",
            orlgraph::LogicalType::matrix(),
            {1.0, 0.0, 0.0, 0.0,
             0.0, 1.0, 0.0, 0.0,
             0.0, 0.0, 1.0, 0.0,
             0.0, 0.0, 0.0, 1.0}),
        make_static_value_definition("vec3",
            orlgraph::LogicalType::vector(),
            {0.0, 0.0, 0.0}),
        make_static_value_definition("vec4",
            orlgraph::LogicalType::vec4(),
            {0.0, 0.0, 0.0, 0.0}),
    };
}

bool register_compiled_stdlib_nodes(orlgraph::NodeRegistry& registry,
    std::string* error)
{
    const std::filesystem::path root{ORL_STDLIB_DIR};
    const auto register_file =
        [&registry, error](const std::filesystem::path& path,
            std::string use_path,
            std::vector<std::string> exported_functions) {
        orlcomp::NodeImportOptions options;
        options.use_path = std::move(use_path);
        options.exported_functions = std::move(exported_functions);
        const auto compiled =
            orlcomp::compile_node_definitions_to_oro_file(
                path.string(), options);
        if (!compiled.ok()) {
            const bool helper = !compiled.diagnostics.empty()
                && std::all_of(compiled.diagnostics.begin(),
                    compiled.diagnostics.end(),
                    [](const orlcomp::AnalysisDiagnostic& diagnostic) {
                        return diagnostic.code == "ORL_IMPORT_FUNCTION";
                    });
            if (helper) {
                return true;
            }
            if (error != nullptr && error->empty()) {
                *error = compiled.diagnostics.empty()
                    ? "Failed to compile " + path.string()
                    : compiled.diagnostics.front().code + ": "
                        + compiled.diagnostics.front().message;
            }
            return false;
        }
        const auto registered =
            orlcomp::register_orl_node_definitions_from_oro(
                registry, compiled.text);
        if (!registered.ok()) {
            if (error != nullptr && error->empty()) {
                *error = registered.diagnostics.empty()
                    ? "Failed to register " + options.use_path
                    : registered.diagnostics.front().code + ": "
                        + registered.diagnostics.front().message;
            }
            return false;
        }
        return true;
    };
    const std::string_view categories[] = {
        "solver", "constraint", "auto_weight", "deformer",
    };
    for (const auto category : categories) {
        const auto directory = root / std::string{category};
        std::error_code status;
        if (!std::filesystem::is_directory(directory, status)) {
            if (error != nullptr && error->empty()) {
                *error = "Stdlib node directory is missing: "
                    + directory.string();
            }
            return false;
        }
        for (const auto& entry :
            std::filesystem::directory_iterator(directory))
        {
            if (!entry.is_regular_file()
                || entry.path().extension() != ".orl")
            {
                continue;
            }
            const auto stem = entry.path().stem().string();
            std::vector<std::string> exported_functions{
                std::string{category} + "_" + stem};
            if (category == "deformer" && stem == "delta_mush") {
                exported_functions = {
                    "deformer_delta_mush_smooth",
                    "deformer_delta_mush_copy",
                    "deformer_delta_mush_capture",
                    "deformer_delta_mush",
                };
            }
            if (!register_file(
                    entry.path(),
                    std::string{category} + "/" + stem,
                    std::move(exported_functions)))
            {
                return false;
            }
        }
    }
    return true;
}

void add_interface_input(orlgraph::GraphModule& module,
    const orlgraph::StableId& id, std::string name,
    orlgraph::LogicalType type, std::string shape_symbol)
{
    module.add_input(orlgraph::InterfacePort{
        id, std::move(name), orlgraph::PortDirection::Input,
        std::move(type), orlgraph::Domain::buffer(),
        orlgraph::Shape::one(std::move(shape_symbol)), true, std::nullopt,
        false, id.value, {}, {}});
}

} // namespace

std::string scene_mesh_positions_binding(std::string_view object_name) {
    return scene_binding("scene.mesh", object_name, "positions");
}

std::string scene_mesh_vertex_count_binding(std::string_view object_name) {
    return scene_binding("scene.mesh", object_name, "vertex_count");
}

std::string scene_joint_handles_by_name_binding(
    std::string_view name_regex)
{
    return "scene.rig.joints.by_name." + std::string{name_regex};
}

std::string scene_joint_handle_collection_count_binding(
    std::string_view name_regex)
{
    return "scene.rig.joints.by_name.count:" + std::string{name_regex};
}

std::string scene_weight_buffer_binding(std::string_view component_name) {
    return scene_binding("scene.rig.weights", component_name, "buffer");
}

std::string scene_weight_count_binding(std::string_view component_name) {
    return scene_binding("scene.rig.weights", component_name, "weight_count");
}

std::string scene_inverse_bindings_binding(std::string_view component_name) {
    return scene_binding("scene.rig.deformer", component_name, "inverse_binds");
}

std::string scene_controller_xform_binding(std::string_view component_name) {
    return scene_binding("scene.rig.controller", component_name, "xform");
}

std::string scene_controller_count_binding(std::string_view component_name) {
    return scene_binding("scene.rig.controller", component_name, "count");
}

std::string scene_locator_xform_binding(std::string_view component_name) {
    return scene_binding("scene.rig.locator", component_name, "xform");
}

std::string scene_locator_count_binding(std::string_view component_name) {
    return scene_binding("scene.rig.locator", component_name, "count");
}

std::string scene_mesh_handle_binding(std::string_view object_name) {
    return scene_binding("scene.mesh", object_name, "handle");
}

orlgraph::ValidationResult RigGraph::validate() const {
    return orlgraph::validate(module, registry);
}

RigGraphResourceIds add_lbs_resources(orlgraph::GraphModule& module) {
    RigGraphResourceIds resources{
        StableId{"bind_positions"},
        StableId{"posed_positions"},
        StableId{"joints"},
        StableId{"inverse_binds"},
        StableId{"weights"},
    };
    module.add_resource(orlgraph::Resource{
        resources.bind_positions, "bind_positions",
        orlgraph::LogicalType::buffer(orlgraph::LogicalType::point()),
        orlgraph::Domain::buffer(), orlgraph::Shape::one("vertex_count"),
        orlgraph::AccessMode::Read, false, "bind_positions"});
    module.add_resource(orlgraph::Resource{
        resources.posed_positions, "posed_positions",
        orlgraph::LogicalType::buffer(orlgraph::LogicalType::point()),
        orlgraph::Domain::vertex(), orlgraph::Shape::one("vertex_count"),
        orlgraph::AccessMode::Write, true, "posed_positions"});
    module.add_resource(orlgraph::Resource{
        resources.joints, "joints",
        orlgraph::LogicalType::buffer(orlgraph::LogicalType::struct_type("Joint")),
        orlgraph::Domain::joint(), orlgraph::Shape::one("joint_count"),
        orlgraph::AccessMode::Read, false, "joints"});
    module.add_resource(orlgraph::Resource{
        resources.inverse_binds, "inverse_binds",
        orlgraph::LogicalType::buffer(orlgraph::LogicalType::matrix()),
        orlgraph::Domain::joint(), orlgraph::Shape::one("joint_count"),
        orlgraph::AccessMode::ReadWrite, false, "inverse_binds"});
    module.add_resource(orlgraph::Resource{
        resources.weights, "weights",
        orlgraph::LogicalType::buffer(orlgraph::LogicalType::struct_type("Weight")),
        orlgraph::Domain::vertex(), orlgraph::Shape::one("weight_count"),
        orlgraph::AccessMode::Read, false, "weights"});
    return resources;
}

bool register_rig_node_definitions(orlgraph::NodeRegistry& registry,
    std::string* error)
{
    std::string view_error;
    if (!register_rig_handle_views(
            orlcomp::global_handle_view_registry(), &view_error))
    {
        if (error != nullptr && error->empty()) {
            *error = "Handle view registration failed: "
                + view_error;
        }
        return false;
    }

    const RigGraphResourceIds resources{
        StableId{"bind_positions"},
        StableId{"posed_positions"},
        StableId{"joints"},
        StableId{"inverse_binds"},
        StableId{"weights"},
    };
    bool result = true;
    const auto register_definition =
        [&registry, error, &result](orlgraph::NodeDefinition definition) {
            std::string registration_error;
            if (!registry.register_definition(std::move(definition),
                    &registration_error))
            {
                result = false;
                if (error != nullptr && error->empty()) {
                    *error = std::move(registration_error);
                }
            }
        };
    register_definition(make_computed_joints_definition());
    register_definition(make_capture_definition(resources));
    register_definition(make_deform_definition(resources));
    for (auto& definition : make_input_definitions()) {
        register_definition(std::move(definition));
    }
    if (!register_compiled_stdlib_nodes(registry, error)) {
        return false;
    }
    return result;
}

RigGraph make_lbs_graph() {
    RigGraph graph;
    graph.module.module_id = "orlrig.lbs";
    graph.resources = add_lbs_resources(graph.module);
    add_interface_input(graph.module, graph.resources.bind_positions,
        "bind_positions", orlgraph::LogicalType::buffer(orlgraph::LogicalType::point()),
        "vertex_count");
    add_interface_input(graph.module, graph.resources.weights,
        "weights", orlgraph::LogicalType::buffer(orlgraph::LogicalType::struct_type("Weight")),
        "weight_count");
    graph.module.add_output(orlgraph::InterfacePort{
        graph.resources.posed_positions, "posed_positions",
        orlgraph::PortDirection::Output,
        orlgraph::LogicalType::buffer(orlgraph::LogicalType::point()),
        orlgraph::Domain::buffer(), orlgraph::Shape::one("vertex_count"),
        true, std::nullopt, false, "posed_positions", {}, {}});

    register_rig_node_definitions(graph.registry);
    graph.module.add_node(orlgraph::NodeInstance{
        StableId{"capture_bind"}, StableId{"orlrig.deformer.lbs.capture_bind"},
        "capture_bind", {}, {}, orlgraph::InlinePolicy::Never});
    graph.module.add_node(orlgraph::NodeInstance{
        StableId{"deform"}, StableId{"orlrig.deformer.lbs.evaluate"},
        "deform", {}, {}, orlgraph::InlinePolicy::Never});

    graph.module.add_connection(orlgraph::Connection{
        orlgraph::Endpoint::graph_input(graph.resources.bind_positions),
        orlgraph::Endpoint::node_port(
            StableId{"deform"}, StableId{"bind_positions"})});
    graph.module.add_connection(orlgraph::Connection{
        orlgraph::Endpoint::graph_input(graph.resources.weights),
        orlgraph::Endpoint::node_port(
            StableId{"deform"}, StableId{"weights"})});
    graph.module.add_connection(orlgraph::Connection{
        orlgraph::Endpoint::node_port(
            StableId{"capture_bind"}, StableId{"inverse_binds"}),
        orlgraph::Endpoint::node_port(
            StableId{"deform"}, StableId{"inverse_binds"})});
    graph.module.add_connection(orlgraph::Connection{
        orlgraph::Endpoint::node_port(
            StableId{"deform"}, StableId{"posed_positions"}),
        orlgraph::Endpoint::graph_output(graph.resources.posed_positions)});
    return graph;
}

} // namespace orlrig
