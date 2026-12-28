#include <catch2/catch_all.hpp>

#include "orl_parser.h"

using namespace orlcomp;

namespace {

void RequireParses(const std::string &source) {
    Parser parser(source);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());
    REQUIRE(parser.Ast() != nullptr);
}

void RequireRejects(const std::string &source) {
    Parser parser(source);
    REQUIRE_FALSE(parser.Parse());
    REQUIRE_FALSE(parser.Errors().empty());
}

} // namespace

TEST_CASE("syntax accepts scalar handle declarations and signatures",
    "[orl][syntax][handle]")
{
    RequireParses(R"(
        handle joint_handle;
        joint_handle select(joint_handle value, handle generic) {
            joint_handle result = value;
            return result;
        }
    )");
}

TEST_CASE("syntax accepts handle topology helpers",
    "[orl][syntax][handle][topology]")
{
    RequireParses(R"(
        handle joint_handle;
        int walk(joint_handle end) {
            joint_handle parent = joint_parent(end);
            while (handle_valid(parent)) {
                parent = joint_handle_invalid();
            }
            return joint_is_ancestor(end, end);
        }
    )");
}

TEST_CASE("syntax rejects handle arrays and universal handle buffers",
    "[orl][syntax][handle][error]")
{
    RequireRejects(R"(
        handle joint_handle;
        int invalid() { joint_handle values[4]; return 0; }
    )");
    RequireRejects(R"(
        handle joint_handle;
        int invalid(handle values[]) { return 0; }
    )");
}

TEST_CASE("syntax accepts union handle buffers",
    "[orl][syntax][handle][buffer][union]")
{
    RequireParses(R"(
        handle joint_handle;
        handle locator_handle;
        handle any_handle = joint_handle | locator_handle;
        int inspect(any_handle values[], int count) {
            if (count > 0 && values[0] == values[0]) {
                return 1;
            }
            return 0;
        }
    )");
}

TEST_CASE("syntax accepts exact nominal handle buffers",
    "[orl][syntax][handle][buffer]")
{
    RequireParses(R"(
        handle joint_handle;
        int inspect(joint_handle values[], int count) {
            if (count > 0 && values[0] == values[0]) {
                return 1;
            }
            return 0;
        }
    )");
}

TEST_CASE("syntax accepts dispatch-sized local arrays",
    "[orl][syntax][array][dispatch]")
{
    RequireParses(R"(
        export int working(int count) {
            int values[count];
            values[0] = 1;
            return values[0];
        }
    )");
}

TEST_CASE("syntax accepts scalar vector point normal and matrix declarations", "[orl][syntax][declaration]") {
    const std::string src =
        "int declarations() {\n"
        "    int count = 3;\n"
        "    float weight = 0.5;\n"
        "    string label = \"joint_0\";\n"
        "    vector tangent(1, 0, 0);\n"
        "    normal surface_normal(0, 1, 0);\n"
        "    point position(1, 2, 3);\n"
        "    matrix transform(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1);\n"
        "    return count;\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax accepts typed mesh and skeleton buffer parameters", "[orl][syntax][buffer]") {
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
    REQUIRE(parser.Errors().empty());

    const auto *function = dynamic_cast<const FunctionDefinitionStatement *>(parser.Ast()->items[0].get());
    REQUIRE(function != nullptr);
    REQUIRE(function->parameters.size() == 4);
    REQUIRE(function->parameters[0].type_name == "point");
    REQUIRE(function->parameters[0].is_buffer);
    REQUIRE(function->parameters[1].type_name == "matrix");
    REQUIRE(function->parameters[1].is_buffer);
    REQUIRE(function->parameters[2].type_name == "float");
    REQUIRE(function->parameters[2].is_buffer);
    REQUIRE_FALSE(function->parameters[3].is_buffer);
}

TEST_CASE("syntax accepts vector component access", "[orl][syntax][component]") {
    const std::string src =
        "float components() {\n"
        "    vector direction(1, 2, 3);\n"
        "    vec4 homogeneous(4, 5, 6, 1);\n"
        "    return direction.x + direction.y + direction.z + homogeneous.w;\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax accepts quaternion construction and operations", "[orl][syntax][quaternion]") {
    const std::string src =
        "vector rotate_direction() {\n"
        "    quat bind_rotation(0, 0, 0, 1);\n"
        "    quat pose_rotation(0, 0.70710678, 0, 0.70710678);\n"
        "    quat combined = quat_normalize(quat_mul(bind_rotation, pose_rotation));\n"
        "    quat inverse = quat_conjugate(combined);\n"
        "    vector direction(1, 0, 0);\n"
        "    return quat_rotate(inverse, quat_rotate(combined, direction));\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax accepts vector math intrinsic calls", "[orl][syntax][vector][intrinsic]") {
    const std::string src =
        "float vector_math() {\n"
        "    vector a(1, 0, 0);\n"
        "    vector b(0, 1, 0);\n"
        "    vector perpendicular = cross(a, b);\n"
        "    vector unit = normalize(perpendicular);\n"
        "    vector limited = clamp(unit, -0.5, 0.5);\n"
        "    vector halfway = lerp(a, b, 0.5);\n"
        "    return lerp(clamp(length(limited) + dot(a, b), 0.0, 1.0), halfway.x, 0.25);\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax accepts matrix math intrinsic calls", "[orl][syntax][matrix][intrinsic]") {
    const std::string src =
        "vector transform_point() {\n"
        "    matrix identity = mat_identity();\n"
        "    matrix transform(1, 0, 0, 2,\n"
        "                     0, 1, 0, 3,\n"
        "                     0, 0, 1, 4,\n"
        "                     0, 0, 0, 1);\n"
        "    matrix combined = mat_mul(identity, transform);\n"
        "    matrix transposed = mat_transpose(combined);\n"
        "    matrix inverse = mat_inverse(transposed);\n"
        "    point value(1, 2, 3);\n"
        "    return mat_mul(inverse, value);\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax accepts custom struct values fields arrays and buffers", "[orl][syntax][struct]") {
    const std::string src =
        "struct Vertex {\n"
        "    point position;\n"
        "    normal surface_normal;\n"
        "    float weight;\n"
        "}\n"
        "Vertex offset_vertex(Vertex source) {\n"
        "    Vertex copy = source;\n"
        "    copy.position = source.position + vector(1, 0, 0);\n"
        "    return copy;\n"
        "}\n"
        "float deform(Vertex vertices[]) {\n"
        "    Vertex local( point(0, 0, 0), normal(0, 1, 0), 0.5 );\n"
        "    vertices[0].weight = local.weight;\n"
        "    return vertices[0].position.x;\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax rejects duplicate and recursive struct definitions", "[orl][syntax][struct][error]") {
    RequireRejects(
        "struct Invalid {\n"
        "    float weight;\n"
        "    int weight;\n"
        "}\n");
    RequireRejects(
        "struct Recursive {\n"
        "    Recursive next;\n"
        "}\n");
}

TEST_CASE("syntax accepts function calls unary operators and precedence", "[orl][syntax][expression]") {
    const std::string src =
        "float magnitude_squared(vector value) {\n"
        "    return dot(value, value);\n"
        "}\n"
        "int expressions() {\n"
        "    int value = -(2 + 3 * 4) % 5;\n"
        "    if (not (value == 0) and (value < 0 or value > 10)) {\n"
        "        return 1;\n"
        "    }\n"
        "    return 0;\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax accepts if else and all loop forms", "[orl][syntax][control-flow]") {
    const std::string src =
        "int control_flow(int limit) {\n"
        "    int i = 0;\n"
        "    int sum = 0;\n"
        "    for (i = 0; i < limit; i = i + 1) {\n"
        "        if (i % 2 == 0) {\n"
        "            continue;\n"
        "        } else {\n"
        "            sum = sum + i;\n"
        "        }\n"
        "    }\n"
        "    while (sum < 20) {\n"
        "        sum = sum + 1;\n"
        "        if (sum == 17) { break; }\n"
        "    }\n"
        "    do {\n"
        "        sum = sum + 1;\n"
        "    } while (sum < 18);\n"
        "    return sum;\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax accepts canonical parallel for", "[orl][syntax][parallel]") {
    RequireParses(
        "int transform(int values[], int count) {\n"
        "    parallel for (int index = 0; index < count; index = index + 1) {\n"
        "        values[index] = values[index] + index;\n"
        "    }\n"
        "    return count;\n"
        "}\n");
}

TEST_CASE("syntax rejects noncanonical parallel for", "[orl][syntax][parallel][error]") {
    RequireRejects(
        "int transform(int values[], int count) {\n"
        "    parallel for (int index = 0; index <= count; index = index + 1) { }\n"
        "    return count;\n"
        "}\n");
}

TEST_CASE("syntax reserves quat as the quaternion type name", "[orl][syntax][quaternion][error]") {
    RequireRejects(
        "int legacy_quaternion_name() {\n"
        "    quaternion rotation(0, 0, 0, 1);\n"
        "    return 0;\n"
        "}\n");
}

TEST_CASE("syntax includes stdlib joint definitions", "[orl][syntax][stdlib][joint]") {
    const std::string src =
        "use joint;\n"
        "matrix bind_joint() {\n"
        "    Joint root = joint_identity();\n"
        "    return joint_local_matrix(root);\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax includes nested stdlib auto-weight modules", "[orl][syntax][stdlib][auto_weight]") {
    const std::string src =
        "use auto_weight/closest_distance;\n"
        "use auto_weight/closest_hierarchy;\n"
        "use auto_weight/closest_joint;\n"
        "use auto_weight/envelope;\n"
        "use auto_weight/heat;\n"
        "use auto_weight/geodesic;\n"
        "use auto_weight/harmonic;\n"
        "use auto_weight/bounded_biharmonic;\n"
        "int bind(point positions[], Joint joints[], Weight weights[], int vcount, int jcount, int wcnt, float dropoff) {\n"
        "    return auto_weight_closest_distance(positions, joints, weights, vcount, jcount, wcnt, dropoff);\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax includes stdlib two-bone IK solver", "[orl][syntax][stdlib][solver]") {
    const std::string src =
        "use rig/handles;\n"
        "use locator;\n"
        "use solver/ik_two_bone;\n"
        "int solve(joint_handle root, joint_handle mid, joint_handle end, "
        "locator_handle target, locator_handle pole) {\n"
        "    return solver_ik_two_bone(root, mid, end, target, pole);\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax includes locator and authoring controller values",
    "[orl][syntax][stdlib][rig]")
{
    RequireParses(
        "use locator;\n"
        "use controller;\n"
        "Locator make_locator() { return locator_identity(); }\n"
        "Controller make_controller() { return controller_identity(); }\n");
}

TEST_CASE("syntax includes stdlib FK solver", "[orl][syntax][stdlib][solver]") {
    const std::string src =
        "use solver/fk;\n"
        "int solve(matrix world[]) {\n"
        "    return solver_fk(world);\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax includes stdlib advanced IK solvers", "[orl][syntax][stdlib][solver]") {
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
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax includes stdlib transform constraints", "[orl][syntax][stdlib][constraint]") {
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

    RequireParses(src);
}

TEST_CASE("syntax includes stdlib lbs deformer", "[orl][syntax][stdlib][deformer]") {
    const std::string src =
        "use deformer/lbs;\n"
        "int skin(point bind[], point out[], matrix inverse_binds[],\n"
        "         Weight weights[], int vcount, int wcnt) {\n"
        "    return deformer_lbs(bind, out, inverse_binds, weights, vcount, wcnt);\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax includes stdlib multi-bind deformer",
    "[orl][syntax][stdlib][deformer]") {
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

    RequireParses(src);
}

TEST_CASE("syntax includes stdlib delta mush deformer", "[orl][syntax][stdlib][deformer]") {
    const std::string src =
        "use deformer/delta_mush;\n"
        "int smooth(point input[], point output[], int offsets[],\n"
        "            int neighbors[], float pins[], int vcount, float step) {\n"
        "    return deformer_delta_mush_smooth(\n"
        "        input, output, offsets, neighbors, pins, vcount, step);\n"
        "}\n"
        "int mush(point input[], point smoothed[], point deltas[],\n"
        "          point output[], float masks[], int vcount,\n"
        "          float envelope, float scale) {\n"
        "    return deformer_delta_mush(\n"
        "        input, smoothed, deltas, output, masks,\n"
        "        vcount, envelope, scale);\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax includes stdlib blend shape deformer", "[orl][syntax][stdlib][deformer]") {
    const std::string src =
        "use deformer/blend_shape;\n"
        "int blend(point input[], point deltas[], float weights[],\n"
        "           float masks[], point output[], int vcount,\n"
        "           int target_count, float envelope) {\n"
        "    return deformer_blend_shape(\n"
        "        input, deltas, weights, masks, output,\n"
        "        vcount, target_count, envelope);\n"
        "}\n";

    RequireParses(src);
}

TEST_CASE("syntax rejects unknown stdlib includes", "[orl][syntax][stdlib][error]") {
    RequireRejects("use missing_stdlib_module;\n");
}

TEST_CASE("syntax rejects incomplete nested stdlib use paths", "[orl][syntax][stdlib][error]") {
    RequireRejects("use auto_weight/;\n");
    RequireRejects("use auto_weight/missing_auto_weight;\n");
}

TEST_CASE("syntax rejects incomplete declarations and control flow", "[orl][syntax][error]") {
    const std::string missing_initializer =
        "int invalid() {\n"
        "    float value = ;\n"
        "    return 0;\n"
        "}\n";
    const std::string missing_condition =
        "int invalid() {\n"
        "    if () { return 0; }\n"
        "}\n";

    Parser declaration_parser(missing_initializer);
    REQUIRE_FALSE(declaration_parser.Parse());
    REQUIRE_FALSE(declaration_parser.Errors().empty());

    Parser condition_parser(missing_condition);
    REQUIRE_FALSE(condition_parser.Parse());
    REQUIRE_FALSE(condition_parser.Errors().empty());
}
