#if __has_include(<catch2/catch_all.hpp>)

#include <algorithm>
#include <string>
#include <variant>
#include <utility>
#include <vector>

#include <catch2/catch_all.hpp>

#include "orlrig/graph_resources.hpp"
#include "orlrig/deformer_execution_plan.hpp"
#include "orlrig/stage_transaction.hpp"

using namespace orlrig;
using namespace orlgraph;

TEST_CASE("standard LBS rig graph exposes resources and dependencies",
    "[orlrig][graph]")
{
    const RigGraph graph = make_lbs_graph();
    const auto validation = graph.validate();
    REQUIRE(validation.ok());
    REQUIRE(validation.schedule.order.size() == 2);
    REQUIRE(validation.schedule.order[0] == StableId{"capture_bind"});
    REQUIRE(validation.schedule.order[1] == StableId{"deform"});

    REQUIRE(graph.module.resource(graph.resources.joints) != nullptr);
    REQUIRE(graph.module.resource(graph.resources.weights) != nullptr);
    REQUIRE(graph.module.resource(graph.resources.posed_positions) != nullptr);
    REQUIRE(graph.module.outputs().contains(graph.resources.posed_positions));
    REQUIRE(graph.module.input(graph.resources.bind_positions)->binding
        == "bind_positions");
    REQUIRE(graph.module.input(graph.resources.joints) == nullptr);
    REQUIRE(graph.module.input(graph.resources.weights)->binding == "weights");
}

TEST_CASE("deformer execution plan compiles graph values and levels",
    "[orlrig][graph][deformer]")
{
    const RigGraph graph = make_lbs_graph();
    const auto compiled = compile_deformer_execution_plan(
        graph.module, graph.registry);

    REQUIRE(compiled);
    REQUIRE(compiled.plan->graph_order
        == std::vector<StableId>{
            StableId{"capture_bind"}, StableId{"deform"}});
    REQUIRE(compiled.plan->levels.size() == 2);
    REQUIRE(compiled.plan->levels[0]
        == std::vector<StableId>{StableId{"capture_bind"}});
    REQUIRE(compiled.plan->levels[1]
        == std::vector<StableId>{StableId{"deform"}});
    REQUIRE(compiled.plan->node_output(
        StableId{"deform"}, StableId{"posed_positions"}) != nullptr);
    REQUIRE(compiled.plan->graph_output(
        StableId{"posed_positions"}) != nullptr);
    REQUIRE(compiled.plan->task(StableId{"deform"})
        ->predecessors == std::vector<StableId>{
            StableId{"capture_bind"}});
    REQUIRE(!compiled.plan->memory_plan.requirements.empty());
    REQUIRE(std::any_of(
        compiled.plan->memory_plan.requirements.begin(),
        compiled.plan->memory_plan.requirements.end(),
        [](const DeformerBufferRequirement& requirement) {
            return requirement.escaped;
        }));
}

TEST_CASE("deformer execution plan follows chained output values",
    "[orlrig][graph][deformer][dag]")
{
    auto rig = make_lbs_graph();
    auto& connections = rig.module.mutable_connections();
    connections.erase(
        std::remove_if(
            connections.begin(), connections.end(),
            [&](const Connection& connection) {
                return connection.source
                        == Endpoint::node_port(
                            StableId{"deform"},
                            StableId{"posed_positions"})
                    && connection.destination
                        == Endpoint::graph_output(
                            rig.resources.posed_positions);
            }),
        connections.end());

    REQUIRE(rig.module.add_node(NodeInstance{
        StableId{"deform_2"},
        StableId{"orlrig.deformer.lbs.evaluate"},
        "deform_2", {}, {}, InlinePolicy::Never}));
    REQUIRE(rig.module.add_connection(Connection{
        Endpoint::node_port(
            StableId{"deform"}, StableId{"posed_positions"}),
        Endpoint::node_port(
            StableId{"deform_2"}, StableId{"bind_positions"})}));
    REQUIRE(rig.module.add_connection(Connection{
        Endpoint::graph_input(rig.resources.weights),
        Endpoint::node_port(
            StableId{"deform_2"}, StableId{"weights"})}));
    REQUIRE(rig.module.add_connection(Connection{
        Endpoint::node_port(
            StableId{"capture_bind"}, StableId{"inverse_binds"}),
        Endpoint::node_port(
            StableId{"deform_2"}, StableId{"inverse_binds"})}));
    REQUIRE(rig.module.add_connection(Connection{
        Endpoint::node_port(
            StableId{"deform_2"}, StableId{"posed_positions"}),
        Endpoint::graph_output(rig.resources.posed_positions)}));

    const auto compiled = compile_deformer_execution_plan(
        rig.module, rig.registry);
    REQUIRE(compiled);
    REQUIRE(compiled.plan->values.size() >= 4);
    REQUIRE(compiled.plan->node_output(
        StableId{"deform"}, StableId{"posed_positions"}) != nullptr);
    REQUIRE(compiled.plan->node_output(
        StableId{"deform_2"}, StableId{"posed_positions"}) != nullptr);
    REQUIRE(compiled.plan->graph_output(
        StableId{"posed_positions"})->id
        == deformer_value_id(Endpoint::node_port(
            StableId{"deform_2"}, StableId{"posed_positions"})));
    const auto& predecessors =
        compiled.plan->task(StableId{"deform_2"})->predecessors;
    REQUIRE(std::find(
        predecessors.begin(), predecessors.end(),
        StableId{"deform"}) != predecessors.end());
    REQUIRE(std::find(
        predecessors.begin(), predecessors.end(),
        StableId{"capture_bind"}) != predecessors.end());
}

TEST_CASE("deformer execution plan keeps independent branches parallel",
    "[orlrig][graph][deformer][levels]")
{
    NodeRegistry registry;
    const auto make_definition = [](std::string id,
        std::vector<Port> inputs) {
        NodeDefinition definition;
        definition.id = StableId{id};
        definition.qualified_name = definition.id.value;
        definition.allowed_stages = GraphStageMask::Deformer;
        definition.implementation.kind = ImplementationKind::Builtin;
        definition.operation = "deformer";
        definition.inputs = std::move(inputs);
        Port output;
        output.id = StableId{"value"};
        output.name = "value";
        output.direction = PortDirection::Output;
        output.cardinality = PortCardinality::Scalar;
        output.type = LogicalType::int64();
        output.required = false;
        definition.outputs.push_back(std::move(output));
        return definition;
    };
    Port input_a;
    input_a.id = StableId{"a"};
    input_a.name = "a";
    input_a.direction = PortDirection::Input;
    input_a.cardinality = PortCardinality::Scalar;
    input_a.type = LogicalType::int64();
    Port input_b = input_a;
    input_b.id = StableId{"b"};
    input_b.name = "b";
    REQUIRE(registry.register_definition(
        make_definition("test.branch_a", {})));
    REQUIRE(registry.register_definition(
        make_definition("test.branch_b", {})));
    REQUIRE(registry.register_definition(
        make_definition("test.merge", {input_a, input_b})));

    GraphModule module;
    module.module_id = "test.deformer.branches";
    InterfacePort output;
    output.id = StableId{"result"};
    output.name = "result";
    output.direction = PortDirection::Output;
    output.type = LogicalType::int64();
    module.add_output(std::move(output));
    module.add_node(NodeInstance{
        StableId{"a"}, StableId{"test.branch_a"}, "a", {}, {},
        InlinePolicy::Never});
    module.add_node(NodeInstance{
        StableId{"b"}, StableId{"test.branch_b"}, "b", {}, {},
        InlinePolicy::Never});
    module.add_node(NodeInstance{
        StableId{"merge"}, StableId{"test.merge"}, "merge", {}, {},
        InlinePolicy::Never});
    module.add_connection(Connection{
        Endpoint::node_port(StableId{"a"}, StableId{"value"}),
        Endpoint::node_port(StableId{"merge"}, StableId{"a"})});
    module.add_connection(Connection{
        Endpoint::node_port(StableId{"b"}, StableId{"value"}),
        Endpoint::node_port(StableId{"merge"}, StableId{"b"})});
    module.add_connection(Connection{
        Endpoint::node_port(StableId{"merge"}, StableId{"value"}),
        Endpoint::graph_output(StableId{"result"})});

    const auto compiled = compile_deformer_execution_plan(
        module, registry);
    REQUIRE(compiled);
    REQUIRE(compiled.plan->levels.size() == 2);
    REQUIRE(compiled.plan->levels[0]
        == std::vector<StableId>{StableId{"a"}, StableId{"b"}});
    REQUIRE(compiled.plan->levels[1]
        == std::vector<StableId>{StableId{"merge"}});
    REQUIRE(std::any_of(
        compiled.plan->dependency_edges.begin(),
        compiled.plan->dependency_edges.end(),
        [](const DeformerDependencyEdge& edge) {
            return edge.kind == DeformerDependencyKind::Data
                && edge.predecessor == StableId{"a"}
                && edge.successor == StableId{"merge"};
        }));
}

TEST_CASE("deformer execution plan preserves writable output aliases",
    "[orlrig][graph][deformer][memory]")
{
    NodeRegistry registry;
    NodeDefinition definition;
    definition.id = StableId{"test.alias_deformer"};
    definition.qualified_name = "test.alias_deformer";
    definition.allowed_stages = GraphStageMask::Deformer;
    definition.implementation.kind = ImplementationKind::Builtin;
    definition.operation = "deformer";

    Port input;
    input.id = StableId{"storage"};
    input.name = "storage";
    input.direction = PortDirection::Input;
    input.cardinality = PortCardinality::Buffer;
    input.type = LogicalType::buffer(LogicalType::point());
    input.domain = Domain::vertex();
    input.shape = Shape::one("vertex_count");
    input.access = AccessMode::Write;
    definition.inputs.push_back(input);

    Port output = input;
    output.id = StableId{"posed"};
    output.name = "posed";
    output.direction = PortDirection::Output;
    output.required = false;
    output.semantic = "posed_positions";
    output.output_source_port = input.id;
    definition.outputs.push_back(output);
    REQUIRE(registry.register_definition(std::move(definition)));

    GraphModule module;
    module.module_id = "test.deformer.alias";
    REQUIRE(module.add_input(InterfacePort{
        StableId{"positions"}, "positions", PortDirection::Input,
        LogicalType::buffer(LogicalType::point()), Domain::vertex(),
        Shape::one("vertex_count"), true, std::nullopt, false,
        "positions", "positions", {}}));
    REQUIRE(module.add_output(InterfacePort{
        StableId{"posed"}, "posed", PortDirection::Output,
        LogicalType::buffer(LogicalType::point()), Domain::vertex(),
        Shape::one("vertex_count"), true, std::nullopt, false,
        "posed", "posed_positions", {}}));
    REQUIRE(module.add_node(NodeInstance{
        StableId{"alias"}, StableId{"test.alias_deformer"}, "alias",
        {}, {}, InlinePolicy::Never}));
    REQUIRE(module.add_connection(Connection{
        Endpoint::graph_input(StableId{"positions"}),
        Endpoint::node_port(StableId{"alias"}, StableId{"storage"})}));
    REQUIRE(module.add_connection(Connection{
        Endpoint::node_port(StableId{"alias"}, StableId{"posed"}),
        Endpoint::graph_output(StableId{"posed"})}));

    const auto compiled = compile_deformer_execution_plan(
        module, registry);
    REQUIRE(compiled);
    const auto* plan_output = compiled.plan->node_output(
        StableId{"alias"}, StableId{"posed"});
    REQUIRE(plan_output != nullptr);
    REQUIRE(plan_output->storage_value.has_value());
    REQUIRE(*plan_output->storage_value
        == deformer_value_id(Endpoint::graph_input(
            StableId{"positions"})));

    const auto requirement = std::find_if(
        compiled.plan->memory_plan.requirements.begin(),
        compiled.plan->memory_plan.requirements.end(),
        [&](const DeformerBufferRequirement& value) {
            return value.value == plan_output->id;
        });
    REQUIRE(requirement
        != compiled.plan->memory_plan.requirements.end());
    REQUIRE(requirement->alias_of == plan_output->storage_value);

    const auto allocation = std::find_if(
        compiled.plan->memory_plan.allocations.begin(),
        compiled.plan->memory_plan.allocations.end(),
        [&](const DeformerMemoryAllocation& value) {
            return value.value == plan_output->id;
        });
    const auto storage_allocation = std::find_if(
        compiled.plan->memory_plan.allocations.begin(),
        compiled.plan->memory_plan.allocations.end(),
        [&](const DeformerMemoryAllocation& value) {
            return value.value == *plan_output->storage_value;
        });
    REQUIRE(allocation
        != compiled.plan->memory_plan.allocations.end());
    REQUIRE(storage_allocation
        != compiled.plan->memory_plan.allocations.end());
    REQUIRE(allocation->slot == storage_allocation->slot);
    REQUIRE(allocation->persistent);
}

TEST_CASE("deformer output aliases require declared writable storage",
    "[orlrig][graph][deformer][validation]")
{
    NodeRegistry registry;
    NodeDefinition definition;
    definition.id = StableId{"test.invalid_alias"};
    definition.qualified_name = "test.invalid_alias";
    definition.allowed_stages = GraphStageMask::Deformer;
    definition.implementation.kind = ImplementationKind::Builtin;
    definition.operation = "deformer";
    Port output;
    output.id = StableId{"posed"};
    output.name = "posed";
    output.direction = PortDirection::Output;
    output.cardinality = PortCardinality::Buffer;
    output.type = LogicalType::buffer(LogicalType::point());
    output.domain = Domain::vertex();
    output.shape = Shape::one("vertex_count");
    output.required = false;
    output.output_source_port = StableId{"missing_storage"};
    definition.outputs.push_back(std::move(output));
    REQUIRE(registry.register_definition(std::move(definition)));

    GraphModule module;
    module.add_output(InterfacePort{
        StableId{"posed"}, "posed", PortDirection::Output,
        LogicalType::buffer(LogicalType::point()), Domain::vertex(),
        Shape::one("vertex_count"), true, std::nullopt, false,
        "posed", "posed_positions", {}});
    module.add_node(NodeInstance{
        StableId{"invalid"}, StableId{"test.invalid_alias"}, "invalid",
        {}, {}, InlinePolicy::Never});
    module.add_connection(Connection{
        Endpoint::node_port(StableId{"invalid"}, StableId{"posed"}),
        Endpoint::graph_output(StableId{"posed"})});

    const auto validation = validate(
        module, registry, GraphStage::Deformer);
    REQUIRE_FALSE(validation.ok());
    REQUIRE(std::any_of(
        validation.diagnostics.begin(),
        validation.diagnostics.end(),
        [](const Diagnostic& diagnostic) {
            return diagnostic.code == "ORLGRAPH_INVALID_OUTPUT_SOURCE";
        }));
    const auto compiled = compile_deformer_execution_plan(
        module, registry);
    REQUIRE_FALSE(compiled);
    REQUIRE(compiled.status
        == DeformerExecutionPlanStatus::InvalidGraph);
}

TEST_CASE("scene input bindings use stable semantic names",
    "[orlrig][graph][scene]")
{
    REQUIRE(std::string{kSceneJointsBinding} == "scene.rig.joints");
    REQUIRE(std::string{kSceneJointCountBinding} == "scene.rig.joint_count");
    REQUIRE(scene_mesh_positions_binding("body")
        == "scene.mesh.body.positions");
    REQUIRE(scene_mesh_vertex_count_binding("body")
        == "scene.mesh.body.vertex_count");
    REQUIRE(scene_joint_handles_by_name_binding("^arm_.*$")
        == "scene.rig.joints.by_name.^arm_.*$");
    REQUIRE(scene_joint_handle_collection_count_binding("^arm_.*$")
        == "scene.rig.joints.by_name.count:^arm_.*$");
    REQUIRE(scene_weight_buffer_binding("weights")
        == "scene.rig.weights.weights.buffer");
    REQUIRE(scene_weight_count_binding("weights")
        == "scene.rig.weights.weights.weight_count");
    REQUIRE(scene_inverse_bindings_binding("deformer")
        == "scene.rig.deformer.deformer.inverse_binds");
    REQUIRE(scene_controller_xform_binding("ctrl")
        == "scene.rig.controller.ctrl.xform");
    REQUIRE(scene_controller_count_binding("ctrl")
        == "scene.rig.controller.ctrl.count");
    REQUIRE(scene_locator_xform_binding("loc")
        == "scene.rig.locator.loc.xform");
    REQUIRE(scene_locator_count_binding("loc")
        == "scene.rig.locator.loc.count");
}

TEST_CASE("standard rig graph registers public stdlib nodes",
    "[orlrig][graph][stdlib]")
{
    const RigGraph graph = make_lbs_graph();
    const std::vector<std::string> definitions{
        "orlrig.auto_weight.closest_joint",
        "orlrig.auto_weight.closest_distance",
        "orlrig.auto_weight.closest_hierarchy",
        "orlrig.auto_weight.envelope",
        "orlrig.auto_weight.heat",
        "orlrig.auto_weight.geodesic",
        "orlrig.auto_weight.harmonic",
        "orlrig.auto_weight.bounded_biharmonic",
        "orlrig.solver.fk",
        "orlrig.solver.ik_two_bone",
        "orlrig.solver.hd_id",
        "orlrig.solver.spline_ik",
        "orlrig.solver.full_body_ik",
        "orlrig.solver.limb_ik",
        "orlrig.solver.single_chain_ik",
        "orlrig.solver.foot_ik",
        "orlrig.solver.spine_ik",
        "orlrig.constraint.aim",
        "orlrig.constraint.aim_locator",
        "orlrig.constraint.copy_xform",
        "orlrig.constraint.copy_translation",
        "orlrig.constraint.copy_rotation",
        "orlrig.constraint.copy_scale",
        "orlrig.constraint.parent",
        "orlrig.input.find_joint",
        "orlrig.input.find_locator",
        "orlrig.input.find_joints_by_name",
        "orlrig.input.find_mesh",
        "orlrig.input.matrix",
        "orlrig.input.vec3",
        "orlrig.input.vec4",
        "orlrig.stage.computed_joints",
        "orlrig.deformer.multi_bind",
    };

    for (const auto& name : definitions) {
        const auto* definition = graph.registry.find(name);
        REQUIRE(definition != nullptr);
        const bool is_scene_input = name.rfind("orlrig.input.", 0) == 0;
        const bool is_static_input =
            name == "orlrig.input.matrix"
            || name == "orlrig.input.vec3"
            || name == "orlrig.input.vec4";
        const bool is_stage_boundary = name.rfind("orlrig.stage.", 0) == 0;
        if (is_stage_boundary) {
            REQUIRE(definition->implementation.kind
                == ImplementationKind::Runtime);
            REQUIRE(definition->allowed_stages
                == GraphStageMask::Deformer);
            REQUIRE(definition->inputs.empty());
            REQUIRE(definition->outputs.size() == 1);
            REQUIRE(definition->output("joints") != nullptr);
            continue;
        }
        if (is_static_input) {
            REQUIRE(definition->implementation.kind
                == ImplementationKind::Builtin);
            REQUIRE(definition->operation == "static_value");
            REQUIRE(definition->allowed_stages == GraphStageMask::All);
            REQUIRE(definition->inputs.empty());
            REQUIRE(definition->outputs.size() == 1);
            REQUIRE(definition->output("value") != nullptr);
            REQUIRE(definition->parameter("value") != nullptr);
            REQUIRE(definition->parameter("value")->default_value.has_value());
            const auto& default_value =
                *definition->parameter("value")->default_value;
            REQUIRE(std::holds_alternative<std::vector<double>>(
                default_value.value));
            const auto& lanes =
                std::get<std::vector<double>>(default_value.value);
            if (name == "orlrig.input.matrix") {
                REQUIRE(definition->output("value")->type
                    == LogicalType::matrix());
                REQUIRE(lanes.size() == 16);
                REQUIRE(lanes[0] == 1.0);
                REQUIRE(lanes[5] == 1.0);
                REQUIRE(lanes[10] == 1.0);
                REQUIRE(lanes[15] == 1.0);
            } else if (name == "orlrig.input.vec3") {
                REQUIRE(definition->output("value")->type
                    == LogicalType::vector());
                REQUIRE(lanes == std::vector<double>({0.0, 0.0, 0.0}));
            } else {
                REQUIRE(definition->output("value")->type
                    == LogicalType::vec4());
                REQUIRE(lanes
                    == std::vector<double>({0.0, 0.0, 0.0, 0.0}));
            }
            continue;
        }
        REQUIRE(definition->implementation.kind
            == (is_scene_input
                ? ImplementationKind::Runtime
                : ImplementationKind::OrlFunction));
        if (is_scene_input) {
            REQUIRE(definition->allowed_stages == GraphStageMask::All);
            const bool is_find_input =
                name.rfind("orlrig.input.find_", 0) == 0;
            if (!is_find_input) {
                REQUIRE(definition->outputs.size() == 1);
                continue;
            }
            if (name == "orlrig.input.find_joints_by_name") {
                REQUIRE(definition->outputs.size() == 2);
                REQUIRE(definition->output("joints") != nullptr);
                REQUIRE(definition->output("joints")->cardinality
                    == PortCardinality::Buffer);
                REQUIRE(definition->output("joints")->type
                    == LogicalType::buffer(
                        LogicalType::handle("orlrig::joint_handle")));
                REQUIRE(definition->output("count") != nullptr);
                REQUIRE(definition->output("count")->type
                    == LogicalType::int64());
                REQUIRE(definition->parameter("name_regex") != nullptr);
                continue;
            }
            REQUIRE(definition->outputs.size() == 1);
            REQUIRE(definition->output("handle") != nullptr);
            REQUIRE(definition->output("index") == nullptr);
            REQUIRE(definition->output("xform") == nullptr);
            if (name == "orlrig.input.find_joint") {
                REQUIRE(definition->output("handle")->type
                    == LogicalType::handle("orlrig::joint_handle"));
            } else if (name == "orlrig.input.find_locator") {
                REQUIRE(definition->output("handle")->type
                    == LogicalType::handle("orlrig::locator_handle"));
            }
            REQUIRE(definition->parameter("name") != nullptr);
        } else {
            REQUIRE(definition->allowed_stages
                == (name.rfind("orlrig.solver.", 0) == 0
                    || name.rfind("orlrig.constraint.", 0) == 0
                    ? GraphStageMask::Solver
                    : GraphStageMask::Deformer));
            if (name == "orlrig.deformer.multi_bind") {
                REQUIRE(definition->outputs.size() == 2);
                REQUIRE(definition->output("status") != nullptr);
                REQUIRE(definition->output("posed_positions") != nullptr);
                continue;
            }
            REQUIRE(definition->outputs.size() == 1);
            REQUIRE(definition->outputs.front().name == "status");
            if (name.rfind("orlrig.solver.", 0) == 0) {
                REQUIRE(definition->parameter("joint_count") == nullptr);
                REQUIRE(definition->input("joints") == nullptr);
            }
        }
    }

    REQUIRE(graph.registry.find("orlrig.input.find_controller")
        == nullptr);
    REQUIRE(graph.registry.find("orlrig.input.legacy_find_joint")
        == nullptr);
    REQUIRE(graph.registry.find("orlrig.input.legacy_find_locator")
        == nullptr);
}

TEST_CASE("multi-bind deformer exposes mesh batch sockets",
    "[orlrig][graph][deformer][multi_bind]")
{
    const auto graph = make_lbs_graph();
    const auto* definition =
        graph.registry.find("orlrig.deformer.multi_bind");
    REQUIRE(definition != nullptr);
    REQUIRE(definition->implementation.kind
        == ImplementationKind::OrlFunction);
    REQUIRE(definition->implementation.module == "deformer/multi_bind");
    REQUIRE(definition->implementation.function == "deformer_multi_bind");
    REQUIRE(definition->allowed_stages == GraphStageMask::Deformer);
    REQUIRE(definition->input("bind_positions") != nullptr);
    REQUIRE(definition->input("output_positions") != nullptr);
    REQUIRE(definition->input("inverse_binds") != nullptr);
    REQUIRE(definition->input("weights") != nullptr);
    REQUIRE(definition->input("joints") != nullptr);
    REQUIRE(definition->input("mesh_offsets") != nullptr);
    REQUIRE(definition->input("mesh_envelopes") != nullptr);
    REQUIRE(definition->input("bind_positions")->shape
        == Shape::one("vertex_count"));
    REQUIRE(definition->input("output_positions")->shape
        == Shape::one("vertex_count"));
    REQUIRE(definition->input("mesh_offsets")->shape
        == Shape::one("mesh_offset_count"));
    REQUIRE(definition->input("mesh_envelopes")->shape
        == Shape::one("mesh_count"));
    REQUIRE(definition->output("status") != nullptr);
    REQUIRE(definition->output("status")->type == LogicalType::int64());
    REQUIRE(definition->output("posed_positions")->direction
        == PortDirection::Output);
    REQUIRE(definition->output("posed_positions")->cardinality
        == PortCardinality::Buffer);
    REQUIRE(definition->output("posed_positions")->type
        == LogicalType::buffer(LogicalType::point()));
    REQUIRE(definition->output("posed_positions")->shape
        == Shape::one("vertex_count"));
    REQUIRE(definition->output("posed_positions")->semantic
        == "posed_positions");
    REQUIRE(definition->output("posed_positions")->output_source_port
        == std::optional<StableId>{StableId{"output_positions"}});
}

TEST_CASE("stdlib deformers expose writable graph outputs",
    "[orlrig][graph][deformer][outputs]")
{
    const auto graph = make_lbs_graph();
    const std::vector<std::pair<std::string, std::vector<std::string>>>
        expected{
            {"orlrig.deformer.lbs", {"posed_positions"}},
            {"orlrig.deformer.lbs_device", {"posed_positions"}},
            {"orlrig.deformer.blend_shape", {"posed_positions"}},
            {"orlrig.deformer.delta_mush_smooth",
                {"smoothed_positions"}},
            {"orlrig.deformer.delta_mush_copy",
                {"smoothed_positions"}},
            {"orlrig.deformer.delta_mush_capture",
                {"smoothed_bind_positions", "deltas"}},
            {"orlrig.deformer.delta_mush", {"posed_positions"}},
        };

    for (const auto& [name, outputs] : expected) {
        const auto* definition = graph.registry.find(name);
        REQUIRE(definition != nullptr);
        for (const auto& output_name : outputs) {
            const auto* output = definition->output(output_name);
            REQUIRE(output != nullptr);
            REQUIRE(output->output_source_port.has_value());
        }
    }
}

TEST_CASE("two-bone solver exposes typed handles and inferred effects",
    "[orlrig][graph][handles][effects]")
{
    const auto graph = make_lbs_graph();
    const auto* definition =
        graph.registry.find("orlrig.solver.ik_two_bone");
    REQUIRE(definition != nullptr);
    REQUIRE(definition->inputs.size() == 5);
    REQUIRE(definition->input("root")->type
        == LogicalType::handle("orlrig::joint_handle"));
    REQUIRE(definition->input("mid")->type
        == LogicalType::handle("orlrig::joint_handle"));
    REQUIRE(definition->input("end")->type
        == LogicalType::handle("orlrig::joint_handle"));
    REQUIRE(definition->input("target")->type
        == LogicalType::handle("orlrig::locator_handle"));
    REQUIRE(definition->input("pole")->type
        == LogicalType::handle("orlrig::locator_handle"));

    REQUIRE(definition->metadata.find("partial_read_joint_ports")
        == definition->metadata.end());
    REQUIRE(definition->metadata.find("partial_write_joint_ports")
        == definition->metadata.end());
    REQUIRE(definition->metadata.find("partial_read_locator_ports")
        == definition->metadata.end());
    REQUIRE(definition->partial_footprint.has_value());
    const auto& footprint = *definition->partial_footprint;
    REQUIRE_FALSE(footprint.global);
    REQUIRE(footprint.handle_effects.size() >= 5);

    const auto access_for = [&footprint](std::string_view parameter) {
        bool reads = false;
        bool writes = false;
        for (const auto& effect : footprint.handle_effects) {
            if (effect.parameter.value != parameter) {
                continue;
            }
            reads = reads
                || effect.access == orlgraph::AccessMode::Read
                || effect.access == orlgraph::AccessMode::ReadWrite;
            writes = writes
                || effect.access == orlgraph::AccessMode::Write
                || effect.access == orlgraph::AccessMode::ReadWrite;
        }
        return reads && writes
            ? orlgraph::AccessMode::ReadWrite
            : writes ? orlgraph::AccessMode::Write
            : orlgraph::AccessMode::Read;
    };
    REQUIRE(access_for("root") == orlgraph::AccessMode::ReadWrite);
    REQUIRE(access_for("mid") == orlgraph::AccessMode::ReadWrite);
    REQUIRE(access_for("end") == orlgraph::AccessMode::Read);
    REQUIRE(access_for("target") == orlgraph::AccessMode::Read);
    REQUIRE(access_for("pole") == orlgraph::AccessMode::Read);
}

TEST_CASE("exact scene handles are not interchangeable",
    "[orlrig][graph][semantics][handle]")
{
    auto rig = make_lbs_graph();
    NodeDefinition sink;
    sink.id = StableId{"test.locator_sink"};
    sink.qualified_name = "test.locator_sink";
    sink.implementation.kind = ImplementationKind::Runtime;
    sink.implementation.runtime_name = "test.locator_sink";
    Port input;
    input.id = StableId{"value"};
    input.name = "value";
    input.direction = PortDirection::Input;
    input.type = LogicalType::handle("orlrig::locator_handle");
    sink.inputs.push_back(std::move(input));
    REQUIRE(rig.registry.register_definition(std::move(sink)));

    const auto validate_connection = [&rig](
        StableId definition, StableId output) {
            GraphModule module;
            module.add_node(NodeInstance{
                StableId{"find"}, std::move(definition),
                "find",
                {{"name", ConstantValue{LogicalType::string(),
                    std::string{"root"}}}},
                {}, InlinePolicy::Default});
            module.add_node(NodeInstance{
                StableId{"sink"}, StableId{"test.locator_sink"}, "sink",
                {}, {}, InlinePolicy::Default});
            REQUIRE(module.add_connection(Connection{
                Endpoint::node_port(StableId{"find"}, std::move(output)),
                Endpoint::node_port(StableId{"sink"}, StableId{"value"})}));
            return validate(module, rig.registry);
        };

    const auto joint_validation = validate_connection(
        StableId{"orlrig.input.find_joint"}, StableId{"handle"});
    REQUIRE_FALSE(joint_validation.ok());
    REQUIRE(std::any_of(joint_validation.diagnostics.begin(),
        joint_validation.diagnostics.end(),
        [](const auto& diagnostic) {
            return diagnostic.code == "ORLGRAPH_TYPE_MISMATCH";
        }));
}

TEST_CASE("semantic IK modules expose separate ORL solver contracts",
    "[orlrig][graph][solver][ik]")
{
    const auto graph = make_lbs_graph();
    const auto* limb = graph.registry.find("orlrig.solver.limb_ik");
    const auto* chain =
        graph.registry.find("orlrig.solver.single_chain_ik");
    const auto* foot = graph.registry.find("orlrig.solver.foot_ik");
    const auto* spine = graph.registry.find("orlrig.solver.spine_ik");

    REQUIRE(limb != nullptr);
    REQUIRE(chain != nullptr);
    REQUIRE(foot != nullptr);
    REQUIRE(spine != nullptr);

    REQUIRE(limb->implementation.module == "solver/limb_ik");
    REQUIRE(limb->implementation.function == "solver_limb_ik");
    REQUIRE(limb->input("rest_upper")->type
        == LogicalType::vector());
    REQUIRE(limb->input("rest_lower")->type
        == LogicalType::vector());
    REQUIRE(limb->input("stretch")->type
        == LogicalType::float64());
    REQUIRE(limb->input("max_stretch")->type
        == LogicalType::float64());
    REQUIRE(limb->input("volume_compensation")->type
        == LogicalType::float64());

    REQUIRE(chain->input("chain")->cardinality
        == PortCardinality::Buffer);
    REQUIRE(chain->input("chain")->type
        == LogicalType::buffer(
            LogicalType::handle("orlrig::joint_handle")));
    REQUIRE(chain->input("target")->type
        == LogicalType::handle("orlrig::locator_handle"));

    REQUIRE(foot->input("chain")->cardinality
        == PortCardinality::Buffer);
    REQUIRE(foot->input("foot_orientation")->type
        == LogicalType::handle("orlrig::locator_handle"));

    REQUIRE(spine->input("spline")->cardinality
        == PortCardinality::Buffer);
    REQUIRE(spine->input("spline")->type
        == LogicalType::buffer(LogicalType::point()));
    REQUIRE(spine->input("world_up")->type
        == LogicalType::handle("orlrig::locator_handle"));
    REQUIRE(spine->input("max_stretch")->type
        == LogicalType::float64());

    // IK/FK mode selection and matching stay in authored graph/viewer
    // behavior rather than becoming a hidden input on the base solvers.
    REQUIRE(limb->input("ik_fk") == nullptr);
    REQUIRE(spine->input("ik_fk") == nullptr);
}

TEST_CASE("stage transaction seeds builtins and publishes joints",
    "[orlrig][graph][transaction]")
{
    StageChannelRegistry registry;
    registry.seed_builtins();
    REQUIRE(registry.contains(
        StableId{std::string{kComputedJointsBinding}}));
    REQUIRE(registry.find_by_semantic("joints") != nullptr);
    REQUIRE(registry.find_descriptor(
        StableId{"stage.rig.computed_locators"}) != nullptr);

    ORL::exec::DeviceBufferView view{0x1000, kJointStride * 2};
    REQUIRE(registry.publish_device(
        StableId{std::string{kComputedJointsBinding}}, view, 2));
    REQUIRE(registry.device_view(
        StableId{std::string{kComputedJointsBinding}})->device_ptr
        == 0x1000);
    REQUIRE(registry.element_count(
        StableId{std::string{kComputedJointsBinding}}) == 2);

    registry.clear_transaction_channels();
    REQUIRE_FALSE(registry.device_view(
        StableId{std::string{kComputedJointsBinding}}).has_value());
}

TEST_CASE("stage transaction compiles joints-only plan for LBS",
    "[orlrig][graph][transaction]")
{
    const RigGraph graph = make_lbs_graph();
    StageChannelRegistry registry;
    registry.seed_builtins();

    const auto compiled = compile_stage_transaction(
        graph.module, graph.registry, &registry);
    REQUIRE(compiled);
    REQUIRE(compiled.plan->requires_channel(
        StableId{std::string{kComputedJointsBinding}}));
    REQUIRE_FALSE(compiled.plan->assets.empty());
    REQUIRE(std::any_of(
        compiled.plan->assets.begin(), compiled.plan->assets.end(),
        [](const StageTransactionAsset& asset) {
            return asset.channel_id.value == "weights"
                || asset.consumer_parameter == "weights";
        }));
}

TEST_CASE("stage transaction includes custom float channel by demand",
    "[orlrig][graph][transaction][custom]")
{
    auto rig = make_lbs_graph();
    StageChannelRegistry registry;
    registry.seed_builtins();
    REQUIRE(registry.register_channel(make_float_transaction_channel(
        "stage.face.blink_weight",
        "Blink Weight",
        "blink_weight")));

    InterfacePort blink;
    blink.id = StableId{"blink_weight"};
    blink.name = "blink_weight";
    blink.direction = PortDirection::Input;
    blink.type = LogicalType::float64();
    blink.domain = Domain::rig();
    blink.shape = Shape::scalar();
    blink.binding = "stage.face.blink_weight";
    blink.semantic = "blink_weight";
    REQUIRE(rig.module.add_input(std::move(blink)));

    const auto compiled = compile_stage_transaction(
        rig.module, rig.registry, &registry);
    REQUIRE(compiled);
    REQUIRE(compiled.plan->requires_channel(
        StableId{std::string{kComputedJointsBinding}}));
    REQUIRE(compiled.plan->requires_channel(
        StableId{"stage.face.blink_weight"}));
}

TEST_CASE("stage transaction discovers solver output channels automatically",
    "[orlrig][graph][transaction][custom]")
{
    GraphModule solver;
    InterfacePort output;
    output.id = StableId{"blink_output"};
    output.name = "blink_output";
    output.direction = PortDirection::Output;
    output.type = LogicalType::float64();
    output.domain = Domain::rig();
    output.binding = "stage.face.blink_weight";
    output.semantic = "blink_weight";
    REQUIRE(solver.add_output(output));

    auto deformer = make_lbs_graph();
    InterfacePort input = output;
    input.id = StableId{"blink_input"};
    input.name = "blink_input";
    input.direction = PortDirection::Input;
    REQUIRE(deformer.module.add_input(input));

    StageChannelRegistry registry;
    registry.seed_builtins();
    REQUIRE(registry.register_graph_outputs(solver));

    const auto compiled = compile_stage_transaction(
        deformer.module, deformer.registry, &registry);
    REQUIRE(compiled);
    REQUIRE(compiled.plan->requires_channel(
        StableId{"stage.face.blink_weight"}));
    REQUIRE(registry.find_descriptor(
        StableId{"stage.face.blink_weight"}) != nullptr);
}

TEST_CASE("stage transaction fails closed without joints producer",
    "[orlrig][graph][transaction][validation]")
{
    const RigGraph graph = make_lbs_graph();
    StageChannelRegistry empty;
    const auto compiled = compile_stage_transaction(
        graph.module, graph.registry, &empty);
    REQUIRE_FALSE(compiled);
    REQUIRE(compiled.status
        == StageTransactionStatus::MissingProducer);
    REQUIRE_FALSE(compiled.errors.empty());
    REQUIRE(compiled.errors.front().find("stage.rig.computed_joints")
        != std::string::npos);
}

TEST_CASE("unregistered custom inputs are ignored by transaction compile",
    "[orlrig][graph][transaction]")
{
    auto rig = make_lbs_graph();
    StageChannelRegistry registry;
    registry.seed_builtins();

    InterfacePort custom;
    custom.id = StableId{"authoring_only"};
    custom.name = "authoring_only";
    custom.direction = PortDirection::Input;
    custom.type = LogicalType::float64();
    custom.binding = "scene.custom.authoring_only";
    custom.semantic = "authoring_only";
    REQUIRE(rig.module.add_input(std::move(custom)));

    const auto compiled = compile_stage_transaction(
        rig.module, rig.registry, &registry);
    REQUIRE(compiled);
    REQUIRE(compiled.plan->requires_channel(
        StableId{std::string{kComputedJointsBinding}}));
    REQUIRE_FALSE(compiled.plan->requires_channel(
        StableId{"scene.custom.authoring_only"}));
}

#endif
