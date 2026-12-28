#if __has_include(<catch2/catch_all.hpp>)

#include <catch2/catch_all.hpp>

#include "orl_codegen.h"
#include "orl_handle_views.hpp"
#include "orl_jit.h"
#include "orl_optimizer.h"
#include "orl_parser.h"
#include <llvm/IR/LLVMContext.h>
#include <llvm/IR/Module.h>

using namespace orlcomp;

TEST_CASE("llvm codegen lowers exact handles as two opaque lanes",
    "[orl][codegen][handle]")
{
    Parser parser(R"(
        handle joint_handle;
        int echo(joint_handle value) {
            if (value == value) { return 1; }
            return 0;
        }
    )", "orlrig");
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_handle_lanes");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("%orl.HandleValue = type { i64, i64 }")
        != std::string::npos);
    REQUIRE(ir.find("handle.type.equal") != std::string::npos);
    REQUIRE(ir.find("__orl_host_entry_echo") != std::string::npos);
    const auto wrapper_start = ir.find(
        "define i64 @__orl_host_entry_echo(");
    REQUIRE(wrapper_start != std::string::npos);
    const auto wrapper_end = ir.find(") {", wrapper_start);
    REQUIRE(wrapper_end != std::string::npos);
    const std::string wrapper_signature = ir.substr(
        wrapper_start, wrapper_end - wrapper_start);
    std::size_t pointer_count = 0;
    std::size_t search_position = 0;
    while ((search_position = wrapper_signature.find(
                "ptr", search_position))
        != std::string::npos)
    {
        ++pointer_count;
        search_position += 3;
    }
    REQUIRE(pointer_count == 4);
}

TEST_CASE("llvm codegen lowers handle topology helpers",
    "[orl][codegen][handle][topology]")
{
    Parser parser(R"(
        handle joint_handle;
        int topology(joint_handle root, joint_handle end) {
            joint_handle parent = joint_parent(end);
            if (handle_valid(parent)) {
                return joint_is_ancestor(root, end);
            }
            return 0;
        }
    )", "orlrig");
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_handle_topology");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());
    const auto ir = codegen.DumpIR();
    REQUIRE(ir.find("__orlrig_joint_parent") != std::string::npos);
    REQUIRE(ir.find("__orlrig_handle_valid") != std::string::npos);
    REQUIRE(ir.find("__orlrig_joint_is_ancestor") != std::string::npos);
}

TEST_CASE("llvm codegen emits IR for arithmetic and control flow", "[orl][codegen]") {
    const std::string src =
        "int addloop(int n) {\n"
        "    int acc = 0;\n"
        "    int i = 0;\n"
        "    while (i < n) {\n"
        "        acc = acc + i;\n"
        "        i = i + 1;\n"
        "    }\n"
        "    return acc;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Ast() != nullptr);

    LlvmIrCodegen codegen("orl_test_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @addloop") != std::string::npos);
    REQUIRE(ir.find("while.cond") != std::string::npos);
    REQUIRE(ir.find("while.body") != std::string::npos);
    REQUIRE(ir.find("ret i64") != std::string::npos);
}

TEST_CASE("llvm CUDA codegen lowers parallel for", "[orl][codegen][cuda][parallel]") {
    const std::string src =
        "int deform(int values[], int count) {\n"
        "    parallel for (int index = 0; index < count; index = index + 1) {\n"
        "        values[index] = values[index] + 1;\n"
        "    }\n"
        "    return count;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_cuda_parallel_module", OrlCodegenTarget::Cuda);
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("__orl_global_id") != std::string::npos);
    REQUIRE(ir.find("parallel.body") != std::string::npos);
}

TEST_CASE("llvm CUDA codegen lowers skinning parallel for", "[orl][codegen][cuda][parallel][skinning]") {
    const std::string src =
        "struct Weight {\n"
        "    float weight;\n"
        "    int joint;\n"
        "}\n"
        "int deform(point input_positions[], point output_positions[], matrix bone_matrices[], "
        "Weight weights[], int vertex_count, int weight_cnt) {\n"
        "    parallel for (int vertex = 0; vertex < vertex_count; vertex = vertex + 1) {\n"
        "        point bind_position = input_positions[vertex];\n"
        "        point skinned(0.0, 0.0, 0.0);\n"
        "        int i = 0;\n"
        "        while (i < weight_cnt) {\n"
        "            Weight cell = weights[vertex * weight_cnt + i];\n"
        "            skinned = skinned + cell.weight * (bone_matrices[cell.joint] * bind_position);\n"
        "            i = i + 1;\n"
        "        }\n"
        "        output_positions[vertex] = skinned;\n"
        "    }\n"
        "    return vertex_count;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_lbs_deformer_cuda_module", OrlCodegenTarget::Cuda);
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());
}

TEST_CASE("llvm codegen lowers vector constructor and calls", "[orl][codegen]") {
    const std::string src =
        "float main() {\n"
        "    vector v1(1, 0, 0);\n"
        "    vector v2(0, 1, 1);\n"
        "    print(dot(v1, v2));\n"
        "    return dot(v1, v2);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Ast() != nullptr);

    LlvmIrCodegen codegen("orl_test_module_vec");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("<3 x double>") != std::string::npos);
    REQUIRE(ir.find("dotmul") != std::string::npos);
    REQUIRE(ir.find("@print(") != std::string::npos);
}

TEST_CASE("llvm codegen lowers vector math intrinsics", "[orl][codegen][intrinsic]") {
    const std::string src =
        "float vector_intrinsics() {\n"
        "    vector x_axis(1, 0, 0);\n"
        "    vector y_axis(0, 1, 0);\n"
        "    vector perpendicular = cross(x_axis, y_axis);\n"
        "    vector unit = normalize(perpendicular);\n"
        "    vector limited = clamp(unit, -0.5, 0.5);\n"
        "    vector blended = lerp(x_axis, y_axis, 0.25);\n"
        "    float magnitude = length(limited);\n"
        "    return lerp(dot(limited, x_axis) + clamp(magnitude, 0.0, 1.0), blended.x, 0.5);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_vector_intrinsic_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("crossx") != std::string::npos);
    REQUIRE(ir.find("vecnormalize") != std::string::npos);
    REQUIRE(ir.find("veclength") != std::string::npos);
    REQUIRE(ir.find("clamp") != std::string::npos);
    REQUIRE(ir.find("lerp") != std::string::npos);
}

TEST_CASE("llvm codegen preserves global_id for GPU lowering", "[orl][codegen][intrinsic][gpu]") {
    const std::string src =
        "int work_item() {\n"
        "    return global_id();\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_global_id_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("call i64 @__orl_global_id()") != std::string::npos);
    REQUIRE(ir.find("declare i64 @__orl_global_id()") != std::string::npos);
}

TEST_CASE("llvm codegen lowers atomic_add on an int buffer", "[orl][codegen][atomic]") {
    const std::string src =
        "int bump(int values[], int index, int amount) {\n"
        "    return atomic_add(values[index], amount);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_atomic_add_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());
    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("atomicrmw add") != std::string::npos);

    LlvmIrCodegen cuda("orl_atomic_add_cuda", OrlCodegenTarget::Cuda);
    REQUIRE(cuda.Generate(*parser.Ast()));
    REQUIRE(cuda.DumpIR().find("addrspace(1)") != std::string::npos);
}

TEST_CASE("llvm codegen rejects atomic_add on a scalar", "[orl][codegen][atomic]") {
    const std::string src =
        "int bump(int value) {\n"
        "    return atomic_add(value, 1);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    LlvmIrCodegen codegen("orl_atomic_add_scalar");
    REQUIRE_FALSE(codegen.Generate(*parser.Ast()));
}

TEST_CASE("llvm codegen rejects global_id arguments", "[orl][codegen][intrinsic][gpu]") {
    const std::string src =
        "int invalid_work_item() {\n"
        "    return global_id(1);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_invalid_global_id_module");
    REQUIRE_FALSE(codegen.Generate(*parser.Ast()));
    REQUIRE_FALSE(codegen.Errors().empty());
}

TEST_CASE("llvm codegen lowers parallel for for host and CUDA targets", "[orl][codegen][parallel]") {
    const std::string src =
        "int transform(int values[], int count) {\n"
        "    parallel for (int index = 0; index < count; index = index + 1) {\n"
        "        values[index] = values[index] + index;\n"
        "    }\n"
        "    return count;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen host_codegen("orl_parallel_host_module");
    REQUIRE(host_codegen.Generate(*parser.Ast()));
    const std::string host_ir = host_codegen.DumpIR();
    REQUIRE(host_ir.find("@__orl_parallel_for") != std::string::npos);
    REQUIRE(host_ir.find("@orl.parallel.body.0") != std::string::npos);
    REQUIRE(host_ir.find("parallel.for.inc") == std::string::npos);
    REQUIRE(host_ir.find("__orl_global_id") == std::string::npos);

    LlvmIrCodegen cuda_codegen("orl_parallel_cuda_module", OrlCodegenTarget::Cuda);
    REQUIRE(cuda_codegen.Generate(*parser.Ast()));
    const std::string cuda_ir = cuda_codegen.DumpIR();
    REQUIRE(cuda_ir.find("@__orl_global_id") != std::string::npos);
    REQUIRE(cuda_ir.find("parallel.for.inc") == std::string::npos);
    REQUIRE(cuda_ir.find("parallel.body") != std::string::npos);
}

TEST_CASE("llvm codegen lowers matrix math intrinsics", "[orl][codegen][intrinsic][matrix]") {
    const std::string src =
        "vector matrix_intrinsics() {\n"
        "    matrix identity = mat_identity();\n"
        "    matrix translation(1, 0, 0, 2,\n"
        "                       0, 1, 0, 3,\n"
        "                       0, 0, 1, 4,\n"
        "                       0, 0, 0, 1);\n"
        "    matrix combined = mat_mul(identity, translation);\n"
        "    matrix transpose = mat_transpose(combined);\n"
        "    matrix inverse = mat_inverse(transpose);\n"
        "    vector position(1, 2, 3);\n"
        "    return mat_mul(inverse, position);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_matrix_intrinsic_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("[16 x double]") != std::string::npos);
    REQUIRE(ir.find("matmul") != std::string::npos);
    REQUIRE(ir.find("mattranspose") != std::string::npos);
    REQUIRE(ir.find("matinverse") != std::string::npos);
    REQUIRE(ir.find("matvecmul") != std::string::npos);
}

TEST_CASE("llvm codegen lowers custom structs and struct buffers", "[orl][codegen][struct]") {
    const std::string src =
        "struct Vertex {\n"
        "    point position;\n"
        "    float weight;\n"
        "}\n"
        "Vertex copy_vertex(Vertex source) {\n"
        "    Vertex copy = source;\n"
        "    copy.weight = source.weight + 0.25;\n"
        "    return copy;\n"
        "}\n"
        "float update_vertices(Vertex vertices[]) {\n"
        "    point origin(0, 0, 0);\n"
        "    Vertex local(origin, 0.5);\n"
        "    Vertex cache[2];\n"
        "    cache[0] = local;\n"
        "    vertices[0].weight = local.weight;\n"
        "    return cache[0].position.x + vertices[0].position.x;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_struct_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("Vertex = type") != std::string::npos);
    REQUIRE(ir.find("structins") != std::string::npos);
    REQUIRE(ir.find("fieldaddr") != std::string::npos);
    REQUIRE(ir.find("getelementptr inbounds %Vertex") != std::string::npos);
}

TEST_CASE("llvm codegen lowers stdlib joint helpers", "[orl][codegen][stdlib][joint]") {
    const std::string src =
        "use joint;\n"
        "matrix skin_from_joints(Joint joints[], matrix inverse_binds[], int index) {\n"
        "    matrix world = joint_world_matrix(joints, index);\n"
        "    return joint_skin_matrix(world, inverse_binds[index]);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_stdlib_joint_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("Joint = type") != std::string::npos);
    REQUIRE(ir.find("define [16 x double] @joint_local_matrix") != std::string::npos);
    REQUIRE(ir.find("define [16 x double] @joint_world_matrix") != std::string::npos);
    REQUIRE(ir.find("define [16 x double] @joint_skin_matrix") != std::string::npos);
}

TEST_CASE("llvm codegen lowers type constructors in expressions", "[orl][codegen][constructor]") {
    const std::string src =
        "point origin_world(matrix world) {\n"
        "    return world * point(0.0, 0.0, 0.0);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_expr_ctor_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("declare i64 @point") == std::string::npos);
    REQUIRE(ir.find("matvec") != std::string::npos);
}

TEST_CASE("llvm codegen folds exact handle is tests",
    "[orl][codegen][handle][is]")
{
    Parser parser(R"(
        handle joint_handle;
        int check(joint_handle value) {
            if (value is joint_handle) {
                return 1;
            }
            return 2;
        }
    )", "orlrig");
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_handle_is_specialization_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());
    const auto ir = codegen.DumpIR();
    REQUIRE(ir.find("handle.type.equal") == std::string::npos);
    REQUIRE(ir.find("ret i64 1") != std::string::npos);
}

TEST_CASE("llvm codegen lowers closest-joint auto-weight", "[orl][codegen][stdlib][auto_weight]") {
    const std::string src =
        "use auto_weight/closest_joint;\n"
        "int bind(point positions[], Joint joints[], Weight weights[], int vcount, int jcount, int wcnt, float dropoff) {\n"
        "    return auto_weight_closest_joint(positions, joints, weights, vcount, jcount, wcnt, dropoff);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_stdlib_closest_joint_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @auto_weight_closest_joint") != std::string::npos);
}

TEST_CASE("llvm codegen lowers remaining auto-weight algorithms", "[orl][codegen][stdlib][auto_weight]") {
    const std::string src =
        "use auto_weight/closest_distance;\n"
        "use auto_weight/closest_hierarchy;\n"
        "use auto_weight/closest_joint;\n"
        "use auto_weight/envelope;\n"
        "use auto_weight/heat;\n"
        "use auto_weight/geodesic;\n"
        "use auto_weight/harmonic;\n"
        "use auto_weight/bounded_biharmonic;\n"
        "int bind_joint(point positions[], Joint joints[], Weight weights[], int vcount, int jcount, int wcnt, float dropoff) {\n"
        "    return auto_weight_closest_hierarchy(positions, joints, weights, vcount, jcount, wcnt, dropoff);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_stdlib_auto_weight_rest_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @auto_weight_closest_distance") != std::string::npos);
    REQUIRE(ir.find("define i64 @auto_weight_closest_hierarchy") != std::string::npos);
    REQUIRE(ir.find("define i64 @auto_weight_closest_joint") != std::string::npos);
    REQUIRE(ir.find("define i64 @auto_weight_envelope") != std::string::npos);
    REQUIRE(ir.find("define i64 @auto_weight_heat") != std::string::npos);
    REQUIRE(ir.find("define i64 @auto_weight_geodesic") != std::string::npos);
    REQUIRE(ir.find("define i64 @auto_weight_harmonic") != std::string::npos);
    REQUIRE(ir.find("define i64 @auto_weight_bounded_biharmonic") != std::string::npos);
}

TEST_CASE("llvm codegen lowers stdlib FK solver", "[orl][codegen][stdlib][solver]") {
    const std::string src =
        "use solver/fk;\n"
        "int solve(matrix world[]) {\n"
        "    return solver_fk(world);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_stdlib_fk_solver_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define [16 x double] @solver_fk_world_matrix") != std::string::npos);
    REQUIRE(ir.find("define i64 @solver_fk") != std::string::npos);
}

TEST_CASE("llvm codegen lowers advanced IK solvers", "[orl][codegen][stdlib][solver]") {
    const std::string src =
        "use rig/handles;\n"
        "use locator;\n"
        "use solver/full_body_ik;\n"
        "use solver/limb_ik;\n"
        "use solver/single_chain_ik;\n"
        "use solver/foot_ik;\n"
        "use solver/spine_ik;\n"
        "int solve_body(joint_handle effectors[], locator_handle targets[], int effector_count, int iterations) {\n"
        "    return solver_full_body_ik(effectors, targets, effector_count, iterations);\n"
        "}\n"
        "int solve_limb(joint_handle root, joint_handle mid, joint_handle end, locator_handle target, locator_handle pole, vector rest_upper, vector rest_lower, float stretch, float max_stretch, float volume) {\n"
        "    return solver_limb_ik(root, mid, end, target, pole, rest_upper, rest_lower, stretch, max_stretch, volume);\n"
        "}\n"
        "int solve_chain(joint_handle chain[], int chain_count, locator_handle target, int iterations) {\n"
        "    return solver_single_chain_ik(chain, chain_count, target, iterations);\n"
        "}\n"
        "int solve_foot(joint_handle chain[], int chain_count, locator_handle target, locator_handle orientation, int iterations) {\n"
        "    return solver_foot_ik(chain, chain_count, target, orientation, iterations);\n"
        "}\n"
        "int solve_spine(joint_handle root, joint_handle end, point spline[], int point_count, locator_handle up, float stretch, float max_stretch) {\n"
        "    return solver_spine_ik(root, end, spline, point_count, up, stretch, max_stretch);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    auto& registry = global_handle_view_registry();
    registry.clear();
    REQUIRE(registry.register_view({
        "orlrig::joint_handle", "Joint", 1, 1, "joint_arena",
        {
            {"parent", HandleViewFieldKind::Int64, 0,
                "read_joint", "write_joint", "int"},
            {"translation", HandleViewFieldKind::Vec4, 0,
                "read_joint", "write_joint", "vec4"},
            {"rotation", HandleViewFieldKind::Vec4, 1,
                "read_joint", "write_joint", "quat"},
            {"scale", HandleViewFieldKind::Vec4, 2,
                "read_joint", "write_joint", "vec4"},
        }}));
    REQUIRE(registry.register_view({
        "orlrig::locator_handle", "Locator", 1, 1, "locator_arena",
        {{
            "xform", HandleViewFieldKind::Matrix, 0,
            "read_locator", "write_locator", "matrix",
        }}}));
    REQUIRE(registry.register_view({
        "orlrig::joint_handle", "WorldTransform", 1, 1, "joint_arena",
        {{
            "xform", HandleViewFieldKind::Matrix, 0,
            "read_world", "write_world", "matrix",
        }}}));

    LlvmIrCodegen codegen("orl_stdlib_advanced_ik_solver_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @solver_full_body_ik") != std::string::npos);
    REQUIRE(ir.find("define i64 @solver_limb_ik") != std::string::npos);
    REQUIRE(ir.find("define i64 @solver_single_chain_ik")
        != std::string::npos);
    REQUIRE(ir.find("define i64 @solver_foot_ik") != std::string::npos);
    REQUIRE(ir.find("define i64 @solver_spine_ik") != std::string::npos);
    registry.clear();
}

TEST_CASE("llvm codegen lowers implicit solver context",
    "[orl][codegen][solver_context]")
{
    Parser parser(R"(
        int read_context() {
            return solver_context.joint_count
                + solver_context.controller_count;
        }
    )");
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_solver_context_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @read_context(ptr") != std::string::npos);
    REQUIRE(ir.find("__orl_host_entry_read_context") != std::string::npos);
    REQUIRE(ir.find("SolverContext") != std::string::npos);
}

TEST_CASE("llvm codegen lowers implicit hierarchy context and data",
    "[orl][codegen][hierarchy]")
{
    Parser parser(R"(
        use hierarchy;
        int read_hierarchy() {
            return hierarchy_preorder_id(0)
                + hierarchy_context.joint_count
                + hierarchy_data[0];
        }
    )");
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_hierarchy_context_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @read_hierarchy(ptr") != std::string::npos);
    REQUIRE(ir.find("__orl_hierarchy_context") != std::string::npos);
    REQUIRE(ir.find("__orl_hierarchy_data") != std::string::npos);
    REQUIRE(ir.find("__orl_host_entry_read_hierarchy") != std::string::npos);
    REQUIRE(ir.find("HierarchyContext") != std::string::npos);
}

TEST_CASE("llvm codegen lowers transform constraints", "[orl][codegen][stdlib][constraint]") {
    const std::string src =
        "use constraint/aim;\n"
        "use constraint/copy_xform;\n"
        "use constraint/copy_translation;\n"
        "use constraint/copy_rotation;\n"
        "use constraint/copy_scale;\n"
        "use constraint/parent;\n"
        "int aim(source_xform_handle target, destination_xform_handle subject, vector axes[], vector local_up, vector world_up, source_xform_handle up_object, int use_up_object, matrix offset) {\n"
        "    return constraint_aim(target, subject, axes, local_up, world_up, up_object, use_up_object, offset);\n"
        "}\n"
        "int copy_xform(source_xform_handle source, destination_xform_handle destination) {\n"
        "    return constraint_copy_xform(source, destination);\n"
        "}\n"
        "int copy_translation(source_xform_handle source, source_xform_handle sources[], float weights[], int source_count, destination_xform_handle destination, vector offset) {\n"
        "    return constraint_copy_translation(source, sources, weights, source_count, destination, offset);\n"
        "}\n"
        "int copy_rotation(source_xform_handle source, source_xform_handle sources[], float weights[], int source_count, destination_xform_handle destination, quat offset, int shortest) {\n"
        "    return constraint_copy_rotation(source, sources, weights, source_count, destination, offset, shortest);\n"
        "}\n"
        "int copy_scale(source_xform_handle source, destination_xform_handle destination, vector offset) {\n"
        "    return constraint_copy_scale(source, destination, offset);\n"
        "}\n"
        "int parent(source_xform_handle source, source_xform_handle sources[], float weights[], int source_count, destination_xform_handle destination, matrix offset, int shortest) {\n"
        "    return constraint_parent(source, sources, weights, source_count, destination, offset, shortest);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_stdlib_transform_constraints_module");
    codegen.SetHandleTypeIdentities({
        {"constraint::handles::source_xform_handle",
            "orlrig::joint_handle"},
        {"constraint::handles::destination_xform_handle",
            "orlrig::joint_handle"},
    });
    global_handle_view_registry().clear();
    REQUIRE(global_handle_view_registry().register_view({
        "orlrig::joint_handle", "WorldTransform", 1, 1, "joint_arena",
        {{"xform", HandleViewFieldKind::Matrix, 0,
            "read_world", "write_world", "matrix"}}}));
    const bool generated = codegen.Generate(*parser.Ast());
    for (const auto& error : codegen.Errors()) {
        INFO(error);
    }
    REQUIRE(generated);
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @constraint_aim") != std::string::npos);
    REQUIRE(ir.find("define i64 @constraint_copy_xform") != std::string::npos);
    REQUIRE(ir.find("define i64 @constraint_copy_translation") != std::string::npos);
    REQUIRE(ir.find("define i64 @constraint_copy_rotation") != std::string::npos);
    REQUIRE(ir.find("define i64 @constraint_copy_scale") != std::string::npos);
    REQUIRE(ir.find("define i64 @constraint_parent") != std::string::npos);
    global_handle_view_registry().clear();
}

TEST_CASE("llvm CUDA codegen uses the WorldTransform helper ABI",
    "[orl][codegen][cuda][handle][view][world]")
{
    const std::string src =
        "use constraint/parent;\n"
        "int parent(source_xform_handle source, "
        "source_xform_handle sources[], float weights[], int source_count, "
        "destination_xform_handle destination, matrix offset, int shortest) {\n"
        "    return constraint_parent(source, sources, weights, source_count, "
        "destination, offset, shortest);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    auto& registry = global_handle_view_registry();
    registry.clear();
    REQUIRE(registry.register_view({
        "orlrig::joint_handle", "WorldTransform", 1, 3, "joint_arena",
        {{"xform", HandleViewFieldKind::Matrix, 0,
            "read_world", "write_world", "matrix"}}}));
    REQUIRE(registry.register_view({
        "orlrig::locator_handle", "Locator", 1, 3, "locator_arena",
        {{"xform", HandleViewFieldKind::Matrix, 0,
            "read_locator", "write_locator", "matrix"}}}));

    LlvmIrCodegen codegen(
        "orl_cuda_world_transform_helper_abi",
        OrlCodegenTarget::Cuda);
    codegen.SetHandleTypeIdentities({
        {"constraint::handles::source_xform_handle",
            "orlrig::joint_handle"},
        {"constraint::handles::destination_xform_handle",
            "orlrig::joint_handle"},
    });
    const bool generated = codegen.Generate(*parser.Ast());
    for (const auto& error : codegen.Errors()) {
        INFO(error);
    }
    REQUIRE(generated);
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find(
        "define [16 x double] @joint_world_matrix(ptr")
        != std::string::npos);
    REQUIRE(ir.find(
        "define i64 @joint_write_world_matrix(ptr")
        != std::string::npos);
    REQUIRE(ir.find(
        "call i64 @joint_write_world_matrix(ptr")
        != std::string::npos);
    REQUIRE(ir.find(
        "call i64 @joint_write_world_matrix(ptr %")
        != std::string::npos);
    const auto write_call = ir.find(
        "call i64 @joint_write_world_matrix(ptr");
    REQUIRE(write_call != std::string::npos);
    const auto write_line_end = ir.find('\n', write_call);
    REQUIRE(write_line_end != std::string::npos);
    REQUIRE(ir.substr(write_call, write_line_end - write_call)
        .find("[16 x double]") == std::string::npos);

    registry.clear();
}

TEST_CASE("llvm codegen lowers lbs deformer", "[orl][codegen][stdlib][deformer]") {
    const std::string src =
        "use deformer/lbs;\n"
        "int skin(point bind[], point out[], matrix inverse_binds[],\n"
        "         Weight weights[], int vcount, int wcnt) {\n"
        "    return deformer_lbs(bind, out, inverse_binds, weights, vcount, wcnt);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_stdlib_lbs_deformer_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @deformer_lbs") != std::string::npos);
    REQUIRE(ir.find("define i64 @deformer_lbs_capture_bind") != std::string::npos);
}

TEST_CASE("llvm codegen lowers multi-bind deformer",
    "[orl][codegen][stdlib][deformer]") {
    const std::string src =
        "use deformer/multi_bind;\n"
        "int skin(point bind[], point output[], matrix inverse_binds[],\n"
        "         Weight weights[], Joint joints[], int mesh_offsets[],\n"
        "         float mesh_envelopes[], int vcount, int mesh_count,\n"
        "         int joint_count, int weight_count) {\n"
        "    return deformer_multi_bind(\n"
        "        bind, output, inverse_binds, weights, joints,\n"
        "        mesh_offsets, mesh_envelopes, vcount, mesh_count,\n"
        "        joint_count, weight_count);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_multi_bind_deformer_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @deformer_multi_bind")
        != std::string::npos);
}

TEST_CASE("llvm codegen lowers delta mush deformer", "[orl][codegen][stdlib][deformer]") {
    const std::string src =
        "use deformer/delta_mush;\n"
        "int smooth(point input[], point output[], int offsets[],\n"
        "            int neighbors[], float pins[], int vcount, float step) {\n"
        "    return deformer_delta_mush_smooth(\n"
        "        input, output, offsets, neighbors, pins, vcount, step);\n"
        "}\n"
        "int capture(point bind[], point smooth[], point output[],\n"
        "            point deltas[], int vcount) {\n"
        "    return deformer_delta_mush_capture(\n"
        "        bind, smooth, output, deltas, vcount);\n"
        "}\n"
        "int mush(point input[], point smooth[], point deltas[],\n"
        "          point output[], float masks[], int vcount,\n"
        "          float envelope, float scale) {\n"
        "    return deformer_delta_mush(\n"
        "        input, smooth, deltas, output, masks,\n"
        "        vcount, envelope, scale);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_delta_mush_deformer_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @deformer_delta_mush_smooth")
        != std::string::npos);
    REQUIRE(ir.find("define i64 @deformer_delta_mush_capture")
        != std::string::npos);
    REQUIRE(ir.find("define i64 @deformer_delta_mush")
        != std::string::npos);
}

TEST_CASE("llvm codegen lowers blend shape deformer", "[orl][codegen][stdlib][deformer]") {
    const std::string src =
        "use deformer/blend_shape;\n"
        "int blend(point input[], point deltas[], float weights[],\n"
        "           float masks[], point output[], int vcount,\n"
        "           int target_count, float envelope) {\n"
        "    return deformer_blend_shape(\n"
        "        input, deltas, weights, masks, output,\n"
        "        vcount, target_count, envelope);\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen("orl_blend_shape_deformer_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @deformer_blend_shape")
        != std::string::npos);
}

TEST_CASE("llvm codegen rejects unknown custom struct fields", "[orl][codegen][struct][error]") {
    const std::string src =
        "struct Weight {\n"
        "    float value;\n"
        "}\n"
        "float invalid_field() {\n"
        "    Weight item(0.5);\n"
        "    return item.missing;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_invalid_struct_module");
    REQUIRE_FALSE(codegen.Generate(*parser.Ast()));
    REQUIRE_FALSE(codegen.Errors().empty());
}

TEST_CASE("llvm codegen lowers fixed arrays and indexed access", "[orl][codegen]") {
    const std::string src =
        "int sum_buffer() {\n"
        "    int values[3];\n"
        "    values[0] = 4;\n"
        "    values[1] = 5;\n"
        "    values[2] = 6;\n"
        "    int i = 0;\n"
        "    int sum = 0;\n"
        "    while (i < 3) {\n"
        "        sum = sum + values[i];\n"
        "        i = i + 1;\n"
        "    }\n"
        "    return sum;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Ast() != nullptr);

    LlvmIrCodegen codegen("orl_array_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("[3 x i64]") != std::string::npos);
    REQUIRE(ir.find("getelementptr inbounds") != std::string::npos);
}

TEST_CASE("llvm codegen lowers typed mesh buffers to pointers", "[orl][codegen][buffer]") {
    const std::string src =
        "int deform(point vertices[], matrix bones[], float weights[], int vertex_count) {\n"
        "    int i = 0;\n"
        "    while (i < vertex_count) {\n"
        "        vertices[i] = weights[i] * (bones[0] * vertices[i]);\n"
        "        i = i + 1;\n"
        "    }\n"
        "    return vertex_count;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Ast() != nullptr);

    LlvmIrCodegen codegen("orl_buffer_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("define i64 @deform(ptr %vertices, ptr %bones, ptr %weights, i64 %vertex_count)") !=
            std::string::npos);
    REQUIRE(ir.find("getelementptr inbounds <3 x double>") != std::string::npos);
    REQUIRE(ir.find("getelementptr inbounds [16 x double]") != std::string::npos);
}

TEST_CASE("llvm codegen lowers vector component access", "[orl][codegen][component]") {
    const std::string src =
        "float component_sum() {\n"
        "    vector direction(1, 2, 3);\n"
        "    vec4 homogeneous(4, 5, 6, 1);\n"
        "    return direction.x + direction.y + direction.z + homogeneous.w;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_component_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("<4 x double>") != std::string::npos);
    REQUIRE(ir.find("extractelement") != std::string::npos);
}

TEST_CASE("llvm codegen rejects w access on three-component vectors", "[orl][codegen][component]") {
    const std::string src =
        "float invalid_component() {\n"
        "    vector direction(1, 2, 3);\n"
        "    return direction.w;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_invalid_component_module");
    REQUIRE_FALSE(codegen.Generate(*parser.Ast()));
    REQUIRE_FALSE(codegen.Errors().empty());
}

TEST_CASE("llvm codegen lowers quaternion operations", "[orl][codegen][quaternion]") {
    const std::string src =
        "float quaternion_ops() {\n"
        "    quat identity(0, 0, 0, 1);\n"
        "    quat rotation(0, 0.70710678, 0, 0.70710678);\n"
        "    quat combined = quat_normalize(quat_mul(identity, rotation));\n"
        "    quat inverse = quat_conjugate(combined);\n"
        "    vector direction(1, 0, 0);\n"
        "    vector restored = quat_rotate(inverse, quat_rotate(combined, direction));\n"
        "    return restored.x + combined.w;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_quaternion_module");
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    const std::string ir = codegen.DumpIR();
    REQUIRE(ir.find("<4 x double>") != std::string::npos);
    REQUIRE(ir.find("qnormalize") != std::string::npos);
    REQUIRE(ir.find("quatrot") != std::string::npos);
}

TEST_CASE("llvm optimizer runs default pipeline", "[orl][optimizer]") {
    const std::string src =
        "int addloop(int n) {\n"
        "    int acc = 0;\n"
        "    int i = 0;\n"
        "    while (i < n) {\n"
        "        acc = acc + i;\n"
        "        i = i + 1;\n"
        "    }\n"
        "    return acc;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_opt_module");
    REQUIRE(codegen.Generate(*parser.Ast()));

    LlvmOptimizer optimizer(OrlOptimizationLevel::O2);
    llvm::Module *module = const_cast<llvm::Module *>(codegen.GetModule());
    REQUIRE(module != nullptr);
    REQUIRE(optimizer.Optimize(*module));
    REQUIRE(optimizer.Errors().empty());
    REQUIRE(codegen.DumpIR().find("define i64 @addloop") != std::string::npos);
}

TEST_CASE("orl jit executes optimized function", "[orl][jit]") {
    const std::string src =
        "int addloop(int n) {\n"
        "    int acc = 0;\n"
        "    int i = 0;\n"
        "    while (i < n) {\n"
        "        acc = acc + i;\n"
        "        i = i + 1;\n"
        "    }\n"
        "    return acc;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_jit_module");
    REQUIRE(codegen.Generate(*parser.Ast()));

    OrlJitEngine jit;
    REQUIRE(jit.LoadModuleWithOptimization(codegen.ReleaseModule(),
                                           codegen.ReleaseContext(),
                                           OrlOptimizationLevel::O2));
    REQUIRE(jit.Errors().empty());

    const auto result = jit.InvokeInt64("addloop", 5);
    REQUIRE(result.has_value());
    REQUIRE(*result == 10);
}

TEST_CASE("orl jit executes oneTBB-backed parallel for", "[orl][jit][parallel]") {
    const std::string src =
        "int transform(int values[], int unused0[], int unused1[], int unused2[], int unused3[], int count) {\n"
        "    parallel for (int index = 0; index < count; index = index + 1) {\n"
        "        values[index] = values[index] + index;\n"
        "    }\n"
        "    return count;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_tbb_parallel_jit_module");
    REQUIRE(codegen.Generate(*parser.Ast()));

    std::int64_t values[] = {3, 7, 11};
    std::int64_t unused[1] = {};
    const std::array<void *, 5> buffers = {values, unused, unused, unused, unused};

    OrlJitEngine jit;
    REQUIRE(jit.LoadModuleWithOptimization(codegen.ReleaseModule(),
                                           codegen.ReleaseContext(),
                                           OrlOptimizationLevel::O2));
    const auto result = jit.InvokeInt64WithBufferArgs("transform", buffers, 3);
    REQUIRE(result.has_value());
    REQUIRE(*result == 3);
    REQUIRE(values[0] == 3);
    REQUIRE(values[1] == 8);
    REQUIRE(values[2] == 13);
}

TEST_CASE("orl jit exposes selectable target mode", "[orl][jit]") {
    OrlJitEngine native_jit(OrlJitTarget::Native);
    REQUIRE(native_jit.Target() == OrlJitTarget::Native);

    OrlJitEngine cuda_jit(OrlJitTarget::Cuda);
    REQUIRE(cuda_jit.Target() == OrlJitTarget::Cuda);

    OrlJitEngine rocm_jit(OrlJitTarget::Rocm);
    REQUIRE(rocm_jit.Target() == OrlJitTarget::Rocm);
}

#endif
