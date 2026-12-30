#include "project_serialization.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rapidjson/document.h>
#include <rapidjson/prettywriter.h>
#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>

#include "orlgraph/graph_serialization.hpp"
#include "orlrig/abi.hpp"

namespace ORL::viewer_core
{
namespace
{

using Json = rapidjson::Value;
using Allocator = rapidjson::Document::AllocatorType;
using ComponentId = AuthoringDocument::ComponentId;

constexpr const char* kMagic = "ORL_PROJECT";
constexpr std::uint32_t kVersion = 6;

struct SavedJoint {
    std::uint64_t id = 0;
    std::string name;
    std::uint64_t parent = 0;
    orlrig::Joint value = orlrig::make_identity_joint();
};

struct SavedLocator {
    std::uint64_t id = 0;
    std::string name;
    orlrig::Locator value;
};

struct SavedController {
    std::uint64_t id = 0;
    std::string name;
    std::string shape = "circle";
    orlrig::Controller value;
};

struct SavedConstraint {
    std::uint64_t id = 0;
    std::string name;
    orlrig::ConstraintData value;
};

struct SavedAttachment {
    std::uint64_t controller = 0;
    std::uint64_t target = 0;
    AttachmentTargetKind target_kind = AttachmentTargetKind::None;
    glm::mat4 xform{1.0f};
    bool input_drives_target = false;
    bool is_default = false;
};

struct SavedParent {
    std::uint64_t child = 0;
    std::uint64_t parent = 0;
    orlrig::TransformParentKind parent_kind =
        orlrig::TransformParentKind::World;
    glm::mat4 local_offset{1.0f};
    bool inherit_translation = true;
    bool inherit_rotation = true;
    bool inherit_scale = true;
    bool enabled = true;
};

struct SavedWeights {
    bool present = false;
    std::string name;
    std::int64_t weight_count =
        static_cast<std::int64_t>(orlrig::kDefaultWeightCount);
    std::vector<orlrig::Weight> values;
};

struct SavedDeformer {
    bool present = false;
    std::string name;
    std::string type = "lbs";
    std::string mesh_name;
    glm::mat4 bind_model{1.0f};
    bool bound = false;
    std::vector<std::array<double, 4>> bind_positions;
    std::vector<std::array<double, 16>> inverse_binds;
};

struct SavedMesh {
    std::string name;
    std::filesystem::path source_path;
    std::uint32_t source_submesh = 0;
    std::string source_prim;
    glm::mat4 model{1.0f};
    std::size_t vertex_count = 0;
    std::size_t index_count = 0;
    std::optional<orlrig::MeshData> legacy_geometry;
};

struct SavedObject {
    SceneObjectId id = 0;
    std::string name;
    std::string mesh_name;
    bool solver_participates = true;
    glm::mat4 model{1.0f};
    glm::mat4 evaluated_model{1.0f};
};

struct SavedObjectRelation {
    SceneObjectId child = 0;
    SceneObjectParentKind parent_kind = SceneObjectParentKind::World;
    std::uint64_t parent_id = 0;
    glm::mat4 local_offset{1.0f};
    bool inherit_translation = true;
    bool inherit_rotation = true;
    bool inherit_scale = true;
    bool enabled = true;
};

struct SavedProject {
    std::uint64_t format_version = 1;
    Frame frame = frame_gl;
    bool frame_present = false;
    orlgraph::GraphStagesJsonDocument graphs;
    std::vector<std::pair<std::string, std::string>> input_mappings;
    std::vector<SavedJoint> joints;
    std::vector<SavedLocator> locators;
    std::vector<SavedController> controllers;
    std::vector<SavedConstraint> constraints;
    std::vector<SavedAttachment> attachments;
    std::vector<SavedParent> parents;
    std::vector<std::string> curves;
    SavedWeights weights;
    SavedDeformer deformer;
    std::vector<SavedMesh> meshes;
    std::vector<SavedObject> objects;
    std::vector<SavedObjectRelation> object_relations;
    std::vector<std::pair<std::string, std::string>> roles;
    std::vector<std::string> selection;
};

CoreProjectIoResult failure(std::string message) {
    CoreProjectIoResult result;
    result.errors.push_back(std::move(message));
    return result;
}

void add(Json& object, const char* key, Json value, Allocator& allocator) {
    object.AddMember(
        Json{key, allocator}, std::move(value), allocator);
}

Json string_value(std::string_view value, Allocator& allocator) {
    return Json{
        value.data(), static_cast<rapidjson::SizeType>(value.size()),
        allocator};
}

void add_matrix(
    Json& object,
    const char* key,
    const glm::mat4& matrix,
    Allocator& allocator)
{
    Json values(rapidjson::kArrayType);
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            values.PushBack(
                static_cast<double>(matrix[column][row]), allocator);
        }
    }
    add(object, key, std::move(values), allocator);
}

void add_frame(Json& object, const Frame& frame, Allocator& allocator) {
    Json value(rapidjson::kObjectType);
    add(value, "axis_x", Json{Frame::get_axis_x_index(frame.flag)}, allocator);
    add(value, "axis_y", Json{Frame::get_axis_y_index(frame.flag)}, allocator);
    add(value, "axis_z", Json{Frame::get_axis_z_index(frame.flag)}, allocator);
    add(object, "coordinate_frame", std::move(value), allocator);
}

void add_joint_value(
    Json& object,
    const orlrig::Joint& value,
    std::uint64_t parent,
    Allocator& allocator)
{
    Json result(rapidjson::kObjectType);
    add(result, "parent", Json{parent}, allocator);
    add(result, "selected", Json{value.selected}, allocator);
    Json translation(rapidjson::kArrayType);
    for (std::size_t lane = 0; lane < 3; ++lane) {
        translation.PushBack(value.translation[lane], allocator);
    }
    add(result, "translation", std::move(translation), allocator);
    Json rotation(rapidjson::kArrayType);
    for (std::size_t lane = 0; lane < 4; ++lane) {
        rotation.PushBack(value.rotation[lane], allocator);
    }
    add(result, "rotation", std::move(rotation), allocator);
    Json scale(rapidjson::kArrayType);
    for (std::size_t lane = 0; lane < 3; ++lane) {
        scale.PushBack(value.scale[lane], allocator);
    }
    add(result, "scale", std::move(scale), allocator);
    add(object, "value", std::move(result), allocator);
}

void add_component_header(
    Json& object,
    std::uint64_t id,
    std::string_view name,
    Allocator& allocator)
{
    add(object, "id", Json{id}, allocator);
    add(object, "name", string_value(name, allocator), allocator);
}

void add_double_array(
    Json& object,
    const char* key,
    const double* values,
    std::size_t count,
    Allocator& allocator)
{
    Json result(rapidjson::kArrayType);
    for (std::size_t index = 0; index < count; ++index) {
        result.PushBack(values[index], allocator);
    }
    add(object, key, std::move(result), allocator);
}

template <typename T>
const Json* member(
    const Json& object,
    const char* key,
    std::vector<std::string>& errors,
    bool required = true)
{
    if (!object.IsObject() || !object.HasMember(key)) {
        if (required) {
            errors.emplace_back(
                "Project JSON is missing '" + std::string{key} + "'");
        }
        return nullptr;
    }
    return &object[key];
}

bool read_string(
    const Json& object,
    const char* key,
    std::string& result,
    std::vector<std::string>& errors,
    bool required = true)
{
    const auto* value = member<void>(object, key, errors, required);
    if (value == nullptr) {
        return !required;
    }
    if (!value->IsString()) {
        errors.emplace_back(
            "Project field '" + std::string{key} + "' must be a string");
        return false;
    }
    result = value->GetString();
    return true;
}

bool read_u64(
    const Json& object,
    const char* key,
    std::uint64_t& result,
    std::vector<std::string>& errors,
    bool required = true)
{
    const auto* value = member<void>(object, key, errors, required);
    if (value == nullptr) {
        return !required;
    }
    if (!value->IsUint64()) {
        errors.emplace_back(
            "Project field '" + std::string{key}
            + "' must be an unsigned integer");
        return false;
    }
    result = value->GetUint64();
    return true;
}

bool read_i64(
    const Json& object,
    const char* key,
    std::int64_t& result,
    std::vector<std::string>& errors,
    bool required = true)
{
    const auto* value = member<void>(object, key, errors, required);
    if (value == nullptr) {
        return !required;
    }
    if (!value->IsInt64()) {
        errors.emplace_back(
            "Project field '" + std::string{key} + "' must be an integer");
        return false;
    }
    result = value->GetInt64();
    return true;
}

bool read_bool(
    const Json& object,
    const char* key,
    bool& result,
    std::vector<std::string>& errors,
    bool required = true)
{
    const auto* value = member<void>(object, key, errors, required);
    if (value == nullptr) {
        return !required;
    }
    if (!value->IsBool()) {
        errors.emplace_back(
            "Project field '" + std::string{key} + "' must be boolean");
        return false;
    }
    result = value->GetBool();
    return true;
}

bool read_array(
    const Json& object,
    const char* key,
    std::size_t count,
    std::vector<double>& result,
    std::vector<std::string>& errors)
{
    const auto* value = member<void>(object, key, errors);
    if (value == nullptr || !value->IsArray()
        || value->Size() != count)
    {
        errors.emplace_back(
            "Project field '" + std::string{key}
            + "' must contain " + std::to_string(count) + " values");
        return false;
    }
    result.clear();
    for (const auto& entry : value->GetArray()) {
        if (!entry.IsNumber()) {
            errors.emplace_back(
                "Project field '" + std::string{key}
                + "' contains a non-numeric value");
            return false;
        }
        result.push_back(entry.GetDouble());
    }
    return true;
}

bool read_matrix(
    const Json& object,
    const char* key,
    glm::mat4& result,
    std::vector<std::string>& errors)
{
    std::vector<double> values;
    if (!read_array(object, key, 16, values, errors)) {
        return false;
    }
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            result[column][row] =
                static_cast<float>(values[column * 4 + row]);
        }
    }
    return true;
}

bool parse_frame(
    const Json& object,
    Frame& frame,
    std::vector<std::string>& errors)
{
    const auto* value = member<void>(
        object, "coordinate_frame", errors, false);
    if (value == nullptr) {
        return true;
    }
    if (!value->IsObject()) {
        errors.emplace_back("Project coordinate_frame must be an object");
        return false;
    }
    std::uint64_t x = 0;
    std::uint64_t y = 0;
    std::uint64_t z = 0;
    const bool valid = read_u64(*value, "axis_x", x, errors)
        && read_u64(*value, "axis_y", y, errors)
        && read_u64(*value, "axis_z", z, errors);
    if (!valid
        || x > UINT32_MAX || y > UINT32_MAX || z > UINT32_MAX)
    {
        return false;
    }
    frame = Frame(
        static_cast<std::uint32_t>(x),
        static_cast<std::uint32_t>(y),
        static_cast<std::uint32_t>(z));
    if (!frame.valid()) {
        errors.emplace_back("Project coordinate_frame is invalid");
        return false;
    }
    return true;
}

bool read_joint(
    const Json& entry,
    SavedJoint& result,
    std::vector<std::string>& errors)
{
    bool valid = read_u64(entry, "id", result.id, errors)
        && read_string(entry, "name", result.name, errors);
    const auto* value = member<void>(entry, "value", errors);
    if (value == nullptr || !value->IsObject()) {
        errors.emplace_back("Project joint.value must be an object");
        return false;
    }
    std::int64_t parent = 0;
    valid = read_i64(*value, "parent", parent, errors) && valid;
    if (parent < 0) {
        result.parent = 0;
    } else {
        result.parent = static_cast<std::uint64_t>(parent);
    }
    read_i64(*value, "selected", result.value.selected, errors, false);
    std::vector<double> values;
    if (read_array(*value, "translation", 3, values, errors)) {
        std::copy(values.begin(), values.end(), result.value.translation);
    } else {
        valid = false;
    }
    if (read_array(*value, "rotation", 4, values, errors)) {
        std::copy(values.begin(), values.end(), result.value.rotation);
    } else {
        valid = false;
    }
    if (read_array(*value, "scale", 3, values, errors)) {
        std::copy(values.begin(), values.end(), result.value.scale);
    } else {
        valid = false;
    }
    return valid;
}

bool read_locator(
    const Json& entry,
    SavedLocator& result,
    std::vector<std::string>& errors)
{
    bool valid = read_u64(entry, "id", result.id, errors)
        && read_string(entry, "name", result.name, errors);
    valid = read_matrix(entry, "xform", result.value.xform, errors)
        && valid;
    return valid;
}

bool read_controller(
    const Json& entry,
    SavedController& result,
    std::vector<std::string>& errors)
{
    bool valid = read_u64(entry, "id", result.id, errors)
        && read_string(entry, "name", result.name, errors);
    const auto* value = member<void>(entry, "value", errors);
    if (value == nullptr || !value->IsObject()) {
        errors.emplace_back("Project controller.value must be an object");
        return false;
    }
    valid = read_matrix(*value, "xform", result.value.xform, errors)
        && valid;
    valid = read_matrix(
        *value, "input_xform", result.value.input_xform, errors) && valid;
    if (const auto* shape = member<void>(
            entry, "shape", errors, false))
    {
        if (shape->IsString()) {
            result.shape = shape->GetString();
        } else if (shape->IsInt64()) {
            // Compatibility with the original enum-valued project field.
            static const char* names[] = {
                "circle", "square", "triangle", "diamond",
                "star", "cross", "arrow", "polygon"};
            const auto value_index = shape->GetInt64();
            if (value_index < 0
                || value_index
                    >= static_cast<std::int64_t>(
                        sizeof(names) / sizeof(names[0])))
            {
                errors.emplace_back("Controller shape is out of range");
                valid = false;
            } else {
                result.shape = names[value_index];
            }
        } else {
            errors.emplace_back("Controller shape must be a string");
            valid = false;
        }
    }
    return valid;
}

bool read_constraint(
    const Json& entry,
    SavedConstraint& result,
    std::vector<std::string>& errors)
{
    bool valid = read_u64(entry, "id", result.id, errors)
        && read_string(entry, "name", result.name, errors)
        && read_string(entry, "type", result.value.type, errors);
    std::uint64_t value = 0;
    valid = read_u64(entry, "root", value, errors) && valid;
    result.value.root = {value};
    valid = read_u64(entry, "mid", value, errors) && valid;
    result.value.mid = {value};
    valid = read_u64(entry, "end", value, errors) && valid;
    result.value.end = {value};
    valid = read_u64(entry, "target", value, errors) && valid;
    result.value.target = {value};
    valid = read_u64(entry, "pole", value, errors) && valid;
    result.value.pole = {value};
    valid = read_bool(entry, "bound", result.value.bound, errors) && valid;
    return valid;
}

bool read_parent(
    const Json& entry,
    SavedParent& result,
    std::vector<std::string>& errors)
{
    bool valid = read_u64(entry, "child", result.child, errors)
        && read_u64(entry, "parent", result.parent, errors);
    std::int64_t kind = 0;
    valid = read_i64(entry, "parent_kind", kind, errors) && valid;
    if (kind < 0
        || kind > static_cast<std::int64_t>(
            orlrig::TransformParentKind::Locator))
    {
        errors.emplace_back("Transform-parent kind is out of range");
        valid = false;
    } else {
        result.parent_kind =
            static_cast<orlrig::TransformParentKind>(kind);
    }
    valid = read_matrix(
        entry, "local_offset", result.local_offset, errors) && valid;
    valid = read_bool(
        entry, "inherit_translation", result.inherit_translation, errors)
        && valid;
    valid = read_bool(
        entry, "inherit_rotation", result.inherit_rotation, errors)
        && valid;
    valid = read_bool(
        entry, "inherit_scale", result.inherit_scale, errors) && valid;
    read_bool(entry, "enabled", result.enabled, errors, false);
    return valid;
}

bool read_double(
    const Json& object,
    const char* key,
    double& result,
    std::vector<std::string>& errors);

bool read_weights(
    const Json& object,
    SavedWeights& result,
    std::vector<std::string>& errors)
{
    result.present = true;
    bool valid = read_string(
        object, "name", result.name, errors, false);
    valid = read_i64(
        object, "weight_count", result.weight_count, errors) && valid;
    const auto* values = member<void>(object, "values", errors);
    if (values == nullptr || !values->IsArray()) {
        errors.emplace_back("Project weights.values must be an array");
        return false;
    }
    for (const auto& entry : values->GetArray()) {
        if (!entry.IsObject()) {
            errors.emplace_back("Project weight must be an object");
            valid = false;
            continue;
        }
        orlrig::Weight weight{};
        valid = read_double(entry, "weight", weight.weight, errors) && valid;
        valid = read_i64(entry, "joint", weight.joint, errors) && valid;
        result.values.push_back(weight);
    }
    return valid;
}

bool read_double(
    const Json& object,
    const char* key,
    double& result,
    std::vector<std::string>& errors)
{
    const auto* value = member<void>(object, key, errors);
    if (value == nullptr || !value->IsNumber()) {
        errors.emplace_back(
            "Project field '" + std::string{key} + "' must be numeric");
        return false;
    }
    result = value->GetDouble();
    return true;
}

bool read_deformer(
    const Json& object,
    SavedDeformer& result,
    std::vector<std::string>& errors)
{
    result.present = true;
    bool valid = read_string(object, "name", result.name, errors, false);
    valid = read_string(object, "type", result.type, errors) && valid;
    valid = read_string(
        object, "mesh_name", result.mesh_name, errors) && valid;
    valid = read_matrix(
        object, "bind_model", result.bind_model, errors) && valid;
    valid = read_bool(object, "bound", result.bound, errors) && valid;
    const auto* positions = member<void>(
        object, "bind_positions", errors);
    if (positions == nullptr || !positions->IsArray()) {
        errors.emplace_back("Project deformer.bind_positions must be an array");
        valid = false;
    } else {
        for (const auto& value : positions->GetArray()) {
            if (!value.IsArray() || value.Size() != 4) {
                errors.emplace_back("Project bind position is invalid");
                valid = false;
                continue;
            }
            std::array<double, 4> result_value{};
            for (rapidjson::SizeType index = 0; index < 4; ++index) {
                if (!value[index].IsNumber()) {
                    valid = false;
                    break;
                }
                result_value[index] = value[index].GetDouble();
            }
            result.bind_positions.push_back(result_value);
        }
    }
    const auto* inverse = member<void>(
        object, "inverse_binds", errors);
    if (inverse == nullptr || !inverse->IsArray()) {
        errors.emplace_back("Project deformer.inverse_binds must be an array");
        valid = false;
    } else {
        for (const auto& value : inverse->GetArray()) {
            if (!value.IsArray() || value.Size() != 16) {
                errors.emplace_back("Project inverse bind is invalid");
                valid = false;
                continue;
            }
            std::array<double, 16> result_value{};
            for (rapidjson::SizeType index = 0; index < 16; ++index) {
                if (!value[index].IsNumber()) {
                    valid = false;
                    break;
                }
                result_value[index] = value[index].GetDouble();
            }
            result.inverse_binds.push_back(result_value);
        }
    }
    return valid;
}

bool read_scene(
    const Json& object,
    SavedProject& result,
    std::vector<std::string>& errors)
{
    const auto* scene = member<void>(object, "scene", errors, false);
    if (scene == nullptr) {
        return true;
    }
    if (!scene->IsObject()) {
        errors.emplace_back("Project scene must be an object");
        return false;
    }
    if (const auto* meshes = member<void>(
            *scene, "meshes", errors, false))
    {
        if (!meshes->IsArray()) {
            errors.emplace_back("Project scene.meshes must be an array");
            return false;
        }
        for (const auto& entry : meshes->GetArray()) {
            SavedMesh mesh;
            if (!entry.IsObject()
                || !read_string(entry, "name", mesh.name, errors))
            {
                return false;
            }
            std::string path;
            read_string(entry, "path", path, errors, false);
            mesh.source_path = path;
            std::uint64_t submesh = 0;
            if (read_u64(entry, "source_submesh", submesh, errors, false)) {
                mesh.source_submesh = static_cast<std::uint32_t>(submesh);
            }
            read_string(entry, "source_prim", mesh.source_prim, errors, false);
            std::uint64_t vertex_count = 0;
            std::uint64_t index_count = 0;
            read_u64(entry, "vertex_count", vertex_count, errors, false);
            read_u64(entry, "index_count", index_count, errors, false);
            mesh.vertex_count = static_cast<std::size_t>(vertex_count);
            mesh.index_count = static_cast<std::size_t>(index_count);
            orlrig::MeshData legacy;
            bool has_legacy = false;
            if (const auto* positions = member<void>(
                    entry, "positions", errors, false))
            {
                if (!positions->IsArray()) {
                    errors.emplace_back(
                        "Project mesh.positions must be an array");
                    return false;
                }
                has_legacy = true;
                for (const auto& value : positions->GetArray()) {
                    if (!value.IsArray() || value.Size() != 3) {
                        errors.emplace_back("Project mesh position is invalid");
                        return false;
                    }
                    glm::vec3 position{};
                    for (rapidjson::SizeType index = 0; index < 3; ++index) {
                        position[index] =
                            static_cast<float>(value[index].GetDouble());
                    }
                    legacy.positions.push_back(position);
                }
            }
            if (const auto* indices = member<void>(
                    entry, "indices", errors, false))
            {
                if (!indices->IsArray()) {
                    errors.emplace_back("Project mesh.indices must be an array");
                    return false;
                }
                has_legacy = true;
                for (const auto& value : indices->GetArray()) {
                    if (!value.IsUint()) {
                        errors.emplace_back("Project mesh index is invalid");
                        return false;
                    }
                    legacy.indices.push_back(value.GetUint());
                }
            }
            if (entry.HasMember("model")) {
                read_matrix(entry, "model", mesh.model, errors);
            }
            legacy.model = mesh.model;
            if (has_legacy) {
                mesh.vertex_count = legacy.positions.size();
                mesh.index_count = legacy.indices.size();
                mesh.legacy_geometry = std::move(legacy);
            }
            result.meshes.push_back(std::move(mesh));
        }
    }
    if (const auto* objects = member<void>(
            *scene, "objects", errors, false))
    {
        if (!objects->IsArray()) {
            errors.emplace_back("Project scene.objects must be an array");
            return false;
        }
        for (const auto& entry : objects->GetArray()) {
            SavedObject object_value;
            read_u64(entry, "id", object_value.id, errors, false);
            bool valid = read_string(
                entry, "name", object_value.name, errors)
                && read_string(
                    entry, "mesh_name", object_value.mesh_name, errors);
            valid = read_bool(
                entry, "solver_participates",
                object_value.solver_participates, errors, false)
                && valid;
            valid = read_matrix(
                entry, "model", object_value.model, errors) && valid;
            if (entry.HasMember("evaluated_model")) {
                valid = read_matrix(
                    entry, "evaluated_model",
                    object_value.evaluated_model, errors) && valid;
            } else {
                object_value.evaluated_model = object_value.model;
            }
            if (!valid) {
                return false;
            }
            result.objects.push_back(std::move(object_value));
        }
    }
    if (const auto* relations = member<void>(
            *scene, "object_parents", errors, false))
    {
        if (!relations->IsArray()) {
            errors.emplace_back(
                "Project scene.object_parents must be an array");
            return false;
        }
        for (const auto& entry : relations->GetArray()) {
            SavedObjectRelation relation;
            std::int64_t parent_kind = 0;
            bool valid = read_u64(
                entry, "child", relation.child, errors)
                && read_i64(
                    entry, "parent_kind", parent_kind, errors)
                && read_u64(
                    entry, "parent_id", relation.parent_id, errors)
                && read_matrix(
                    entry, "local_offset",
                    relation.local_offset, errors)
                && read_bool(
                    entry, "inherit_translation",
                    relation.inherit_translation, errors)
                && read_bool(
                    entry, "inherit_rotation",
                    relation.inherit_rotation, errors)
                && read_bool(
                    entry, "inherit_scale",
                    relation.inherit_scale, errors);
            read_bool(
                entry, "enabled", relation.enabled, errors, false);
            if (parent_kind < 0
                || parent_kind > static_cast<std::int64_t>(
                    SceneObjectParentKind::SceneObject))
            {
                errors.emplace_back(
                    "Project scene.object_parents has an invalid parent kind");
                valid = false;
            } else {
                relation.parent_kind =
                    static_cast<SceneObjectParentKind>(parent_kind);
            }
            if (!valid) {
                return false;
            }
            result.object_relations.push_back(std::move(relation));
        }
    }
    return true;
}

bool read_input_mappings(
    const Json& object,
    SavedProject& result,
    std::vector<std::string>& errors)
{
    const auto* mappings = member<void>(
        object, "input_mappings", errors, false);
    if (mappings == nullptr) {
        return true;
    }
    if (!mappings->IsObject()) {
        errors.emplace_back("Project input_mappings must be an object");
        return false;
    }
    bool valid = true;
    for (const auto& entry : mappings->GetObject()) {
        if (!entry.value.IsString() || entry.name.GetStringLength() == 0
            || entry.value.GetStringLength() == 0)
        {
            errors.emplace_back(
                "Project input mapping keys and values must be non-empty "
                "strings");
            valid = false;
            continue;
        }
        result.input_mappings.emplace_back(
            entry.name.GetString(), entry.value.GetString());
    }
    return valid;
}

bool read_components(
    const Json& object,
    SavedProject& result,
    std::vector<std::string>& errors)
{
    const auto* components = member<void>(
        object, "components", errors);
    if (components == nullptr || !components->IsObject()) {
        return false;
    }
    bool valid = true;
    const auto read_array = [&](const char* key, auto&& callback) {
        const auto* values = member<void>(
            *components, key, errors, false);
        if (values == nullptr) {
            return;
        }
        if (!values->IsArray()) {
            errors.emplace_back(
                "Project components." + std::string{key}
                + " must be an array");
            valid = false;
            return;
        }
        for (const auto& entry : values->GetArray()) {
            callback(entry);
        }
    };
    read_array("joints", [&](const Json& entry) {
        SavedJoint value;
        if (entry.IsObject()
            && read_joint(entry, value, errors))
        {
            result.joints.push_back(std::move(value));
        } else {
            valid = false;
        }
    });
    read_array("locators", [&](const Json& entry) {
        SavedLocator value;
        if (entry.IsObject()
            && read_locator(entry, value, errors))
        {
            result.locators.push_back(std::move(value));
        } else {
            valid = false;
        }
    });
    read_array("controllers", [&](const Json& entry) {
        SavedController value;
        if (entry.IsObject()
            && read_controller(entry, value, errors))
        {
            result.controllers.push_back(std::move(value));
        } else {
            valid = false;
        }
    });
    read_array("constraints", [&](const Json& entry) {
        SavedConstraint value;
        if (entry.IsObject()
            && read_constraint(entry, value, errors))
        {
            result.constraints.push_back(std::move(value));
        } else {
            valid = false;
        }
    });
    read_array("transform_parents", [&](const Json& entry) {
        SavedParent value;
        if (entry.IsObject() && read_parent(entry, value, errors)) {
            result.parents.push_back(std::move(value));
        } else {
            valid = false;
        }
    });
    read_array("curves", [&](const Json& entry) {
        if (!entry.IsObject()) {
            valid = false;
            return;
        }
        std::string name;
        if (read_string(entry, "name", name, errors)) {
            result.curves.push_back(std::move(name));
        } else {
            valid = false;
        }
    });
    if (const auto* weights = member<void>(
            *components, "weights", errors, false))
    {
        valid = read_weights(*weights, result.weights, errors) && valid;
    }
    if (const auto* deformer = member<void>(
            *components, "deformer", errors, false))
    {
        valid = read_deformer(*deformer, result.deformer, errors) && valid;
    }
    if (const auto* roles = member<void>(
            *components, "roles", errors, false))
    {
        if (!roles->IsObject()) {
            errors.emplace_back("Project components.roles must be an object");
            valid = false;
        } else {
            for (const auto& entry : roles->GetObject()) {
                if (!entry.value.IsString()) {
                    errors.emplace_back("Project role value must be a string");
                    valid = false;
                    continue;
                }
                result.roles.emplace_back(
                    entry.name.GetString(), entry.value.GetString());
            }
        }
    }
    if (const auto* selection = member<void>(
            *components, "selection", errors, false))
    {
        if (!selection->IsArray()) {
            errors.emplace_back(
                "Project components.selection must be an array");
            valid = false;
        } else {
            for (const auto& entry : selection->GetArray()) {
                if (!entry.IsString()) {
                    errors.emplace_back(
                        "Project selection value must be a string");
                    valid = false;
                    continue;
                }
                result.selection.emplace_back(entry.GetString());
            }
        }
    }
    if (const auto* attachments = member<void>(
            *components, "attachments", errors, false))
    {
        if (!attachments->IsArray()) {
            errors.emplace_back(
                "Project components.attachments must be an array");
            valid = false;
        } else {
            for (const auto& entry : attachments->GetArray()) {
                if (!entry.IsObject()) {
                    valid = false;
                    continue;
                }
                SavedAttachment value;
                std::int64_t kind = 0;
                bool entry_valid =
                    read_u64(entry, "controller", value.controller, errors)
                    && read_u64(entry, "target", value.target, errors)
                    && read_i64(entry, "target_kind", kind, errors)
                    && read_matrix(entry, "xform", value.xform, errors)
                    && read_bool(
                        entry, "input_drives_target",
                        value.input_drives_target, errors);
                if (!read_bool(
                        entry, "is_default", value.is_default, errors, false))
                {
                    entry_valid = false;
                }
                if (kind < 0
                    || kind > static_cast<std::int64_t>(
                        AttachmentTargetKind::Locator))
                {
                    errors.emplace_back(
                        "Project attachment target kind is invalid");
                    entry_valid = false;
                } else {
                    value.target_kind =
                        static_cast<AttachmentTargetKind>(kind);
                }
                result.attachments.push_back(std::move(value));
                valid = entry_valid && valid;
            }
        }
    }
    return valid;
}

bool read_file(
    const std::filesystem::path& path,
    std::string& text,
    std::vector<std::string>& errors)
{
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) {
        errors.push_back("Unable to open project file: " + path.string());
        return false;
    }
    text.assign(
        std::istreambuf_iterator<char>{input},
        std::istreambuf_iterator<char>{});
    if (!input.good() && !input.eof()) {
        errors.push_back("Unable to read project file: " + path.string());
        return false;
    }
    return true;
}

std::string json_text(const Json& value) {
    rapidjson::StringBuffer buffer;
    rapidjson::Writer<rapidjson::StringBuffer> writer(buffer);
    value.Accept(writer);
    return buffer.GetString();
}

std::string pretty_json(const Json& value) {
    rapidjson::StringBuffer buffer;
    rapidjson::PrettyWriter<rapidjson::StringBuffer> writer(buffer);
    writer.SetIndent(' ', 2);
    value.Accept(writer);
    return buffer.GetString();
}

void serialize_scene(
    Json& root,
    const SceneModel& scene,
    Allocator& allocator)
{
    Json value(rapidjson::kObjectType);
    Json meshes(rapidjson::kArrayType);
    for (const auto& mesh : scene.meshes()) {
        Json entry(rapidjson::kObjectType);
        add(entry, "name", string_value(mesh.name, allocator), allocator);
        add(entry, "path",
            string_value(mesh.source_path.generic_string(), allocator),
            allocator);
        add(entry, "source_submesh", Json{mesh.source_submesh}, allocator);
        add(entry, "source_prim",
            string_value(mesh.source_prim, allocator), allocator);
        add(entry, "vertex_count",
            Json{static_cast<std::uint64_t>(mesh.vertex_count)}, allocator);
        add(entry, "index_count",
            Json{static_cast<std::uint64_t>(mesh.index_count)}, allocator);
        add_matrix(entry, "model", mesh.model, allocator);
        meshes.PushBack(std::move(entry), allocator);
    }
    add(value, "meshes", std::move(meshes), allocator);
    Json objects(rapidjson::kArrayType);
    for (const auto& object : scene.objects()) {
        Json entry(rapidjson::kObjectType);
        add(entry, "id", Json{object.id}, allocator);
        add(entry, "name", string_value(object.name, allocator), allocator);
        add(entry, "mesh_name",
            string_value(object.mesh_name, allocator), allocator);
        add(entry, "solver_participates",
            Json{object.solver_participates}, allocator);
        add_matrix(entry, "model", object.model, allocator);
        add_matrix(
            entry, "evaluated_model", object.evaluated_model, allocator);
        objects.PushBack(std::move(entry), allocator);
    }
    add(value, "objects", std::move(objects), allocator);
    Json relations(rapidjson::kArrayType);
    for (const auto& relation : scene.object_parents()) {
        Json entry(rapidjson::kObjectType);
        add(entry, "child", Json{relation.child}, allocator);
        add(entry, "parent_kind",
            Json{static_cast<std::int64_t>(relation.parent_kind)},
            allocator);
        add(entry, "parent_id", Json{relation.parent_id}, allocator);
        add_matrix(entry, "local_offset", relation.local_offset, allocator);
        add(entry, "inherit_translation",
            Json{relation.inherit_translation}, allocator);
        add(entry, "inherit_rotation",
            Json{relation.inherit_rotation}, allocator);
        add(entry, "inherit_scale",
            Json{relation.inherit_scale}, allocator);
        add(entry, "enabled", Json{relation.enabled}, allocator);
        relations.PushBack(std::move(entry), allocator);
    }
    add(value, "object_parents", std::move(relations), allocator);
    add(root, "scene", std::move(value), allocator);
}

void serialize_components(
    Json& root,
    const AuthoringDocument& document,
    Allocator& allocator)
{
    const auto& components = document.components();
    Json value(rapidjson::kObjectType);
    const auto joint_ids = components.packed_joint_ids();
    const auto joints = components.packed_joints();
    Json joint_values(rapidjson::kArrayType);
    for (std::size_t index = 0;
        index < joint_ids.size() && index < joints.size(); ++index)
    {
        const auto* meta = components.find(joint_ids[index]);
        if (meta == nullptr) {
            continue;
        }
        std::uint64_t parent = 0;
        if (joints[index].parent >= 0
            && static_cast<std::size_t>(joints[index].parent)
                < joint_ids.size())
        {
            parent = joint_ids[
                static_cast<std::size_t>(joints[index].parent)].value;
        }
        Json entry(rapidjson::kObjectType);
        add_component_header(entry, meta->id.value, meta->name, allocator);
        add_joint_value(entry, joints[index], parent, allocator);
        joint_values.PushBack(std::move(entry), allocator);
    }
    add(value, "joints", std::move(joint_values), allocator);

    Json locators(rapidjson::kArrayType);
    for (const auto id : components.packed_locator_ids()) {
        const auto* meta = components.find(id);
        const auto* locator = components.locator(id);
        if (meta == nullptr || locator == nullptr) {
            continue;
        }
        Json entry(rapidjson::kObjectType);
        add_component_header(entry, id.value, meta->name, allocator);
        add_matrix(entry, "xform", locator->xform, allocator);
        locators.PushBack(std::move(entry), allocator);
    }
    add(value, "locators", std::move(locators), allocator);

    Json controllers(rapidjson::kArrayType);
    Json constraints(rapidjson::kArrayType);
    std::vector<ComponentId> other_ids;
    components.for_each([&](const orlrig::Component& component) {
        if (component.kind == orlrig::ComponentKind::Controller
            || component.kind == orlrig::ComponentKind::Constraint)
        {
            other_ids.push_back(component.id);
        }
    });
    std::sort(other_ids.begin(), other_ids.end(),
        [](ComponentId left, ComponentId right) {
            return left.value < right.value;
        });
    for (const auto id : other_ids) {
        const auto* meta = components.find(id);
        if (meta == nullptr) {
            continue;
        }
        if (meta->kind == orlrig::ComponentKind::Controller) {
            const auto* controller = components.controller(id);
            const auto* shape = document.controller_shape(id);
            if (controller == nullptr) {
                continue;
            }
            const auto* attachment =
                document.controller_attachment(id);
            auto saved_controller = *controller;
            if (attachment != nullptr
                && attachment->target_kind
                    == AttachmentTargetKind::Locator)
            {
                saved_controller.xform =
                    document.controller_world_xform(id);
                saved_controller.input_xform = glm::mat4{1.0f};
            }
            Json entry(rapidjson::kObjectType);
            add_component_header(entry, id.value, meta->name, allocator);
            Json controller_value(rapidjson::kObjectType);
            add_matrix(
                controller_value, "xform", saved_controller.xform, allocator);
            add_matrix(
                controller_value, "input_xform",
                saved_controller.input_xform, allocator);
            add(entry, "value", std::move(controller_value), allocator);
            add(entry, "shape",
                string_value(shape == nullptr ? "circle" : *shape, allocator),
                allocator);
            controllers.PushBack(std::move(entry), allocator);
        } else if (meta->kind == orlrig::ComponentKind::Constraint) {
            const auto* constraint = components.constraint(id);
            if (constraint == nullptr) {
                continue;
            }
            Json entry(rapidjson::kObjectType);
            add_component_header(entry, id.value, meta->name, allocator);
            add(entry, "type",
                string_value(constraint->type, allocator), allocator);
            add(entry, "root", Json{constraint->root.value}, allocator);
            add(entry, "mid", Json{constraint->mid.value}, allocator);
            add(entry, "end", Json{constraint->end.value}, allocator);
            add(entry, "target", Json{constraint->target.value}, allocator);
            add(entry, "pole", Json{constraint->pole.value}, allocator);
            add(entry, "bound", Json{constraint->bound}, allocator);
            constraints.PushBack(std::move(entry), allocator);
        }
    }
    add(value, "controllers", std::move(controllers), allocator);
    add(value, "constraints", std::move(constraints), allocator);

    Json curves(rapidjson::kArrayType);
    components.for_each([&](const orlrig::Component& component) {
        if (component.kind != orlrig::ComponentKind::Curve) {
            return;
        }
        Json entry(rapidjson::kObjectType);
        add_component_header(entry, component.id.value,
            component.name, allocator);
        curves.PushBack(std::move(entry), allocator);
    });
    add(value, "curves", std::move(curves), allocator);

    Json attachments(rapidjson::kArrayType);
    for (const auto id : components.packed_joint_ids()) {
        (void)id;
    }
    components.for_each([&](const orlrig::Component& component) {
        if (component.kind != orlrig::ComponentKind::Controller) {
            return;
        }
        const auto* attachment = document.controller_attachment(component.id);
        if (attachment == nullptr) {
            return;
        }
        Json entry(rapidjson::kObjectType);
        add(entry, "controller", Json{component.id.value}, allocator);
        add(entry, "target", Json{attachment->target.value}, allocator);
        add(entry, "target_kind",
            Json{static_cast<std::int64_t>(attachment->target_kind)},
            allocator);
        add_matrix(
            entry, "xform",
            attachment->target_kind == AttachmentTargetKind::Locator
                ? glm::mat4{1.0f} : attachment->xform,
            allocator);
        add(entry, "input_drives_target",
            Json{attachment->input_drives_target}, allocator);
        add(entry, "is_default",
            Json{attachment->is_default}, allocator);
        attachments.PushBack(std::move(entry), allocator);
    });
    add(value, "attachments", std::move(attachments), allocator);

    Json parents(rapidjson::kArrayType);
    for (const auto& relation : components.transform_parents()) {
        Json entry(rapidjson::kObjectType);
        add(entry, "child", Json{relation.child.value}, allocator);
        add(entry, "parent", Json{relation.parent.value}, allocator);
        add(entry, "parent_kind",
            Json{static_cast<std::int64_t>(relation.parent_kind)},
            allocator);
        add_matrix(entry, "local_offset", relation.local_offset, allocator);
        add(entry, "inherit_translation",
            Json{relation.inherit_translation}, allocator);
        add(entry, "inherit_rotation",
            Json{relation.inherit_rotation}, allocator);
        add(entry, "inherit_scale",
            Json{relation.inherit_scale}, allocator);
        add(entry, "enabled", Json{relation.enabled}, allocator);
        parents.PushBack(std::move(entry), allocator);
    }
    add(value, "transform_parents", std::move(parents), allocator);

    const auto role_id = [&document, &components](std::string_view role_name,
        orlrig::ComponentKind kind) {
        auto id = document.role(role_name);
        if (!id) {
            components.for_each([&](const orlrig::Component& component) {
                if (!id && component.kind == kind) {
                    id = component.id;
                }
            });
        }
        return id;
    };
    const auto weight_id = role_id("weights", orlrig::ComponentKind::Weight);
    if (const auto* weights = components.weight(weight_id)) {
        Json entry(rapidjson::kObjectType);
        if (const auto* meta = components.find(weight_id)) {
            add(entry, "name", string_value(meta->name, allocator), allocator);
        }
        add(entry, "weight_count", Json{weights->weight_cnt}, allocator);
        Json values(rapidjson::kArrayType);
        const auto* source =
            static_cast<const orlrig::Weight*>(weights->weights.data());
        for (std::size_t index = 0; index < weights->weights.count(); ++index) {
            Json weight(rapidjson::kObjectType);
            add(weight, "weight", Json{source[index].weight}, allocator);
            add(weight, "joint", Json{source[index].joint}, allocator);
            values.PushBack(std::move(weight), allocator);
        }
        add(entry, "values", std::move(values), allocator);
        add(value, "weights", std::move(entry), allocator);
    }

    const auto deformer_id = role_id(
        "deformer", orlrig::ComponentKind::Deformer);
    if (const auto* deformer = components.deformer(deformer_id)) {
        Json entry(rapidjson::kObjectType);
        if (const auto* meta = components.find(deformer_id)) {
            add(entry, "name", string_value(meta->name, allocator), allocator);
        }
        add(entry, "type", string_value(deformer->type, allocator), allocator);
        add(entry, "mesh_name",
            string_value(deformer->mesh_name, allocator), allocator);
        add_matrix(entry, "bind_model", deformer->bind_model, allocator);
        add(entry, "bound", Json{deformer->bound}, allocator);
        Json positions(rapidjson::kArrayType);
        const auto* position_source =
            static_cast<const double*>(deformer->bind_positions.data());
        for (std::size_t index = 0;
            index < deformer->bind_positions.count(); ++index)
        {
            Json position(rapidjson::kArrayType);
            for (std::size_t lane = 0; lane < 4; ++lane) {
                position.PushBack(
                    position_source[index * 4 + lane], allocator);
            }
            positions.PushBack(std::move(position), allocator);
        }
        add(entry, "bind_positions", std::move(positions), allocator);
        Json inverse(rapidjson::kArrayType);
        const auto* inverse_source =
            static_cast<const double*>(deformer->inverse_binds.data());
        for (std::size_t index = 0;
            index < deformer->inverse_binds.count(); ++index)
        {
            Json matrix(rapidjson::kArrayType);
            for (std::size_t lane = 0; lane < 16; ++lane) {
                matrix.PushBack(
                    inverse_source[index * 16 + lane], allocator);
            }
            inverse.PushBack(std::move(matrix), allocator);
        }
        add(entry, "inverse_binds", std::move(inverse), allocator);
        add(value, "deformer", std::move(entry), allocator);
    }

    Json roles(rapidjson::kObjectType);
    for (const auto& [role_name, id] : document.roles()) {
        if (const auto* meta = components.find(id)) {
            roles.AddMember(
                string_value(role_name, allocator),
                string_value(meta->name, allocator), allocator);
        }
    }
    add(value, "roles", std::move(roles), allocator);
    Json selection(rapidjson::kArrayType);
    for (const auto id : document.selection()) {
        if (const auto* meta = components.find(id)) {
            selection.PushBack(
                string_value(meta->name, allocator), allocator);
        }
    }
    add(value, "selection", std::move(selection), allocator);
    add(root, "components", std::move(value), allocator);
}

} // namespace

CoreProjectIoResult save_project_json(
    const std::filesystem::path& path,
    const AuthoringDocument& document)
{
    const auto graph = orlgraph::serialize_graph_stages_json(
        document.solver_graph(), document.graph());
    if (!graph.ok) {
        return failure("Unable to serialize project graphs");
    }
    rapidjson::Document graph_document;
    graph_document.Parse(graph.text.data(), graph.text.size());
    if (graph_document.HasParseError() || !graph_document.IsObject()) {
        return failure("Unable to parse serialized project graphs");
    }

    rapidjson::Document document_json;
    document_json.SetObject();
    auto& allocator = document_json.GetAllocator();
    Json header(rapidjson::kObjectType);
    add(header, "magic", string_value(kMagic, allocator), allocator);
    add(header, "format_version", Json{kVersion}, allocator);
    add(document_json, "header", std::move(header), allocator);
    add_frame(document_json, document.coordinate_frame(), allocator);
    Json graph_json(rapidjson::kObjectType);
    graph_json.CopyFrom(graph_document, allocator);
    add(document_json, "graph", std::move(graph_json), allocator);
    Json input_mappings(rapidjson::kObjectType);
    for (const auto& [graph_input, scene_input] :
         document.input_mappings())
    {
        input_mappings.AddMember(
            string_value(graph_input.value, allocator),
            string_value(scene_input.value, allocator),
            allocator);
    }
    add(
        document_json, "input_mappings",
        std::move(input_mappings), allocator);
    serialize_components(document_json, document, allocator);
    serialize_scene(document_json, document.scene(), allocator);

    std::ofstream output(path, std::ios::binary);
    if (!output.is_open()) {
        return failure("Unable to open project output file: " + path.string());
    }
    output << pretty_json(document_json);
    if (!output) {
        return failure("Unable to write project output file: " + path.string());
    }
    CoreProjectIoResult result;
    result.ok = true;
    result.coordinate_frame = document.coordinate_frame();
    result.coordinate_frame_present = true;
    return result;
}

CoreProjectIoResult load_project_json(
    const std::filesystem::path& path,
    AuthoringDocument& document)
{
    std::string text;
    CoreProjectIoResult result;
    if (!read_file(path, text, result.errors)) {
        return result;
    }
    rapidjson::Document input;
    input.Parse(text.data(), text.size());
    if (input.HasParseError() || !input.IsObject()) {
        return failure("The project file is not valid JSON");
    }
    const auto* header = member<void>(
        input, "header", result.errors);
    std::string magic;
    std::uint64_t version = 0;
    if (header == nullptr || !header->IsObject()
        || !read_string(*header, "magic", magic, result.errors)
        || !read_u64(*header, "format_version", version, result.errors)
        || magic != kMagic
        || version < 1 || version > kVersion)
    {
        result.errors.emplace_back("Unsupported ORL project header");
        return result;
    }
    SavedProject saved;
    saved.format_version = version;
    if (!parse_frame(input, saved.frame, result.errors)) {
        return result;
    }
    saved.frame_present = input.HasMember("coordinate_frame");
    const auto* graph = member<void>(input, "graph", result.errors);
    if (graph == nullptr || !graph->IsObject()) {
        return result;
    }
    saved.graphs = orlgraph::deserialize_graph_stages_json(
        json_text(*graph), true);
    if (!saved.graphs.ok) {
        result.errors.emplace_back("Unable to deserialize project graphs");
        return result;
    }
    if (!read_components(input, saved, result.errors)
        || !read_input_mappings(input, saved, result.errors)
        || !read_scene(input, saved, result.errors)
        || !result.errors.empty())
    {
        return result;
    }
    const auto project_directory = path.parent_path();
    for (auto& mesh : saved.meshes) {
        if (!mesh.source_path.empty() && mesh.source_path.is_relative()) {
            mesh.source_path =
                (project_directory / mesh.source_path).lexically_normal();
        }
    }

    document.clear();
    if (saved.frame_present
        && !document.adopt_coordinate_frame(saved.frame, nullptr))
    {
        return failure("Unable to adopt the project coordinate frame");
    }

    std::unordered_map<std::uint64_t, ComponentId> id_map;
    std::unordered_map<std::uint64_t, std::int64_t> joint_indices;
    for (std::size_t index = 0; index < saved.joints.size(); ++index) {
        joint_indices[saved.joints[index].id] =
            static_cast<std::int64_t>(index);
    }
    for (auto value : saved.joints) {
        if (value.parent == 0) {
            value.value.parent = -1;
        } else {
            const auto parent = joint_indices.find(value.parent);
            if (parent == joint_indices.end()) {
                return failure(
                    "Joint '" + value.name
                    + "' references an unknown parent");
            }
            value.value.parent = parent->second;
        }
        const auto id = document.create_joint(value.name, value.value);
        if (!id) {
            return failure("Unable to restore joint '" + value.name + "'");
        }
        id_map[value.id] = id;
    }
    for (const auto& value : saved.locators) {
        const auto id =
            document.create_locator_without_default_controller(
                value.name, value.value);
        if (!id) {
            return failure("Unable to restore locator '" + value.name + "'");
        }
        id_map[value.id] = id;
    }
    for (const auto& value : saved.controllers) {
        std::string error;
        const auto id = document.create_controller(
            value.name, value.value, value.shape, &error);
        if (!id) {
            return failure(error.empty()
                ? "Unable to restore controller '" + value.name + "'"
                : error);
        }
        id_map[value.id] = id;
    }
    for (const auto& name : saved.curves) {
        const auto id = document.create_curve(name);
        if (!id) {
            return failure("Unable to restore curve '" + name + "'");
        }
    }
    for (const auto& value : saved.constraints) {
        const auto remap = [&id_map](ComponentId old) {
            const auto found = id_map.find(old.value);
            return found == id_map.end() ? ComponentId{} : found->second;
        };
        auto constraint = value.value;
        constraint.root = remap(constraint.root);
        constraint.mid = remap(constraint.mid);
        constraint.end = remap(constraint.end);
        constraint.target = remap(constraint.target);
        constraint.pole = remap(constraint.pole);
        if (!constraint.root || !constraint.mid || !constraint.end
            || !constraint.target || !constraint.pole
            || !document.create_constraint(value.name, constraint))
        {
            return failure("Unable to restore constraint '" + value.name + "'");
        }
    }
    for (const auto& value : saved.attachments) {
        const auto controller = id_map.find(value.controller);
        const auto target = id_map.find(value.target);
        if (controller == id_map.end() || target == id_map.end()) {
            return failure("Unable to restore controller attachment");
        }
        std::string error;
        const bool attached = value.is_default
            ? document.attach_default_controller(
                controller->second, target->second, &error)
            : document.attach_controller(
                controller->second, target->second, &error);
        if (!attached)
        {
            return failure(error.empty()
                ? "Unable to restore controller attachment" : error);
        }
        auto* attachment =
            document.controller_attachment(controller->second);
        attachment->target_kind = value.target_kind;
        attachment->xform = value.target_kind == AttachmentTargetKind::Locator
            ? glm::mat4{1.0f} : value.xform;
        attachment->input_drives_target = value.input_drives_target;
        if (value.target_kind == AttachmentTargetKind::Locator) {
            const auto* locator =
                document.components().locator(target->second);
            if (locator == nullptr) {
                return failure("Unable to restore locator controller target");
            }
            if (auto* controller_value =
                    document.components().controller(controller->second))
            {
                controller_value->xform = locator->xform;
                controller_value->input_xform = glm::mat4{1.0f};
            }
        }
    }
    if (saved.format_version < 4) {
        // Version 3 predates automatic locator representations. Preserve
        // existing user attachments and add defaults only to otherwise
        // unrepresented locators.
        for (const auto& value : saved.locators) {
            const auto found = id_map.find(value.id);
            if (found == id_map.end()
                || document.attached_controller(found->second))
            {
                continue;
            }
            std::string error;
            if (!document.ensure_locator_default_controller(
                    found->second, &error))
            {
                return failure(error.empty()
                    ? "Unable to restore locator default controller"
                    : error);
            }
        }
    }
    for (const auto& value : saved.parents) {
        const auto child = id_map.find(value.child);
        const auto parent = id_map.find(value.parent);
        if (child == id_map.end()
            || (value.parent != 0 && parent == id_map.end()))
        {
            return failure("Unable to restore transform parent");
        }
        orlrig::TransformParentRelation relation;
        relation.child = child->second;
        relation.parent = value.parent == 0
            ? ComponentId{} : parent->second;
        relation.parent_kind = value.parent_kind;
        relation.local_offset = value.local_offset;
        relation.inherit_translation = value.inherit_translation;
        relation.inherit_rotation = value.inherit_rotation;
        relation.inherit_scale = value.inherit_scale;
        relation.enabled = value.enabled;
        std::string error;
        if (!document.components().set_transform_parent(
                relation, &error))
        {
            return failure(error.empty()
                ? "Unable to restore transform parent" : error);
        }
    }

    const auto create_buffer_components = [&]() {
        if (saved.weights.present) {
            const auto name = saved.weights.name.empty()
                ? std::string{"weights"} : saved.weights.name;
            const auto id = document.create_weight(name);
            if (!id) {
                return false;
            }
            document.set_role("weights", id);
            auto* weights = document.components().weight(id);
            if (weights == nullptr
                || !weights->weights.resize(saved.weights.values.size()))
            {
                return false;
            }
            for (std::size_t index = 0;
                index < saved.weights.values.size(); ++index)
            {
                if (!weights->weights.write(
                        index, saved.weights.values[index]))
                {
                    return false;
                }
            }
            weights->weight_cnt = saved.weights.weight_count;
        }
        if (saved.deformer.present) {
            const auto name = saved.deformer.name.empty()
                ? std::string{"deformer"} : saved.deformer.name;
            const auto id = document.create_deformer(name);
            if (!id) {
                return false;
            }
            document.set_role("deformer", id);
            auto* deformer = document.components().deformer(id);
            if (deformer == nullptr
                || !deformer->bind_positions.resize(
                    saved.deformer.bind_positions.size())
                || !deformer->inverse_binds.resize(
                    saved.deformer.inverse_binds.size()))
            {
                return false;
            }
            for (std::size_t index = 0;
                index < saved.deformer.bind_positions.size(); ++index)
            {
                if (!deformer->bind_positions.write(
                        index, saved.deformer.bind_positions[index].data(),
                        sizeof(double) * 4))
                {
                    return false;
                }
            }
            for (std::size_t index = 0;
                index < saved.deformer.inverse_binds.size(); ++index)
            {
                if (!deformer->inverse_binds.write(
                        index, saved.deformer.inverse_binds[index].data(),
                        sizeof(double) * 16))
                {
                    return false;
                }
            }
            deformer->type = saved.deformer.type;
            deformer->mesh_name = saved.deformer.mesh_name;
            deformer->bind_model = saved.deformer.bind_model;
            deformer->bound = saved.deformer.bound;
        }
        return true;
    };
    if (!create_buffer_components()) {
        return failure("Unable to restore project weight/deformer data");
    }
    document.clear_roles();
    for (const auto& [role_name, component_name] : saved.roles) {
        if (const auto* component =
                document.components().find(component_name))
        {
            document.set_role(role_name, component->id);
        }
    }
    if (document.role("weights") == ComponentId{}
        && saved.weights.present)
    {
        if (const auto* component = document.components().find(
                saved.weights.name.empty() ? "weights" : saved.weights.name))
        {
            document.set_role("weights", component->id);
        }
    }
    if (document.role("deformer") == ComponentId{}
        && saved.deformer.present)
    {
        if (const auto* component = document.components().find(
                saved.deformer.name.empty()
                    ? "deformer" : saved.deformer.name))
        {
            document.set_role("deformer", component->id);
        }
    }
    std::vector<ComponentId> selection;
    for (const auto& name : saved.selection) {
        if (const auto* component = document.components().find(name)) {
            selection.push_back(component->id);
        }
    }
    document.select_components(selection);
    document.clear_pending_mesh_geometry();
    for (const auto& mesh : saved.meshes) {
        MeshReference reference;
        reference.name = mesh.name;
        reference.source_path = mesh.source_path;
        reference.source_submesh = mesh.source_submesh;
        reference.source_prim = mesh.source_prim;
        reference.model = mesh.model;
        reference.vertex_count = mesh.vertex_count;
        reference.index_count = mesh.index_count;
        if (!document.scene().add_mesh(std::move(reference))) {
            return failure(
                "Unable to restore scene mesh '" + mesh.name + "'");
        }
        if (mesh.legacy_geometry.has_value()) {
            document.set_pending_mesh_geometry(
                mesh.name, *mesh.legacy_geometry);
        } else if (mesh.vertex_count != 0
            && mesh.source_path.empty())
        {
            result.warnings.push_back(
                "Mesh '" + mesh.name
                + "' has no source path and no legacy geometry arrays");
        }
    }
    for (const auto& object : saved.objects) {
        if (document.scene().add_object(
                object.name, object.mesh_name, object.model, object.id)
            == 0)
        {
            return failure(
                "Unable to restore scene object '" + object.name + "'");
        }
        if (!document.scene().set_object_evaluated_model(
                object.id, object.evaluated_model))
        {
            return failure(
                "Unable to restore evaluated transform for scene object '"
                + object.name + "'");
        }
        if (!document.scene().set_object_solver_participates(
                object.id, object.solver_participates))
        {
            return failure(
                "Unable to restore solver participation for scene object '"
                + object.name + "'");
        }
    }
    for (const auto& saved_relation : saved.object_relations) {
        SceneObjectParentRelation relation;
        relation.child = saved_relation.child;
        relation.parent_kind = saved_relation.parent_kind;
        relation.parent_id = saved_relation.parent_id;
        relation.local_offset = saved_relation.local_offset;
        relation.inherit_translation = saved_relation.inherit_translation;
        relation.inherit_rotation = saved_relation.inherit_rotation;
        relation.inherit_scale = saved_relation.inherit_scale;
        relation.enabled = saved_relation.enabled;
        if (relation.parent_kind == SceneObjectParentKind::Joint
            || relation.parent_kind == SceneObjectParentKind::Locator)
        {
            const auto mapped = id_map.find(relation.parent_id);
            if (mapped == id_map.end()) {
                return failure(
                    "Unable to restore parent relation for scene object "
                    + std::to_string(relation.child));
            }
            const auto* parent = document.components().find(mapped->second);
            const auto expected_kind =
                relation.parent_kind == SceneObjectParentKind::Joint
                    ? orlrig::ComponentKind::Joint
                    : orlrig::ComponentKind::Locator;
            if (parent == nullptr || parent->kind != expected_kind) {
                return failure(
                    "Unable to restore parent relation for scene object "
                    + std::to_string(relation.child));
            }
            relation.parent_id = mapped->second.value;
        }
        if (!document.scene().set_object_parent(
                relation.child, relation, glm::mat4{1.0f}, false))
        {
            return failure(
                "Unable to restore parent relation for scene object "
                + std::to_string(relation.child));
        }
    }
    document.set_stage_graphs(
        std::move(saved.graphs.solver),
        std::move(saved.graphs.deformer));
    for (const auto& [graph_input, scene_input] : saved.input_mappings) {
        std::string mapping_error;
        if (!document.map_input(
                orlgraph::StableId{graph_input},
                orlgraph::StableId{scene_input},
                &mapping_error))
        {
            return failure(
                mapping_error.empty()
                    ? "Unable to restore graph input mapping"
                    : mapping_error);
        }
    }
    result.ok = true;
    result.coordinate_frame = document.coordinate_frame();
    result.coordinate_frame_present = saved.frame_present;
    return result;
}

} // namespace ORL::viewer_core
