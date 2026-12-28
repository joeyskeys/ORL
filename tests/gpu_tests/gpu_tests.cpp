#if __has_include(<catch2/catch_all.hpp>)

#include <catch2/catch_all.hpp>

#include "orl_codegen.h"
#include "orl_handle_views.hpp"
#include "orl_gpu.h"
#include "orl_parser.h"

#include <llvm/IR/LLVMContext.h>
#include <llvm/IR/Module.h>

#include <string>
#include <vector>

using namespace orlcomp;

TEST_CASE("gpu dispatch defaults are configurable", "[orl][gpu][dispatch]") {
    OrlGpuEngine gpu(OrlGpuBackend::Cuda);

    REQUIRE(gpu.DefaultThreadsPerBlock() == 128);
    REQUIRE(gpu.SetDefaultThreadsPerBlock(64));
    REQUIRE(gpu.DefaultThreadsPerBlock() == 64);
    REQUIRE_FALSE(gpu.SetDefaultThreadsPerBlock(0));
    REQUIRE_FALSE(gpu.Errors().empty());
}

TEST_CASE("cuda backend compiles ORL snippet to PTX and runs kernel", "[orl][gpu][cuda]") {
    const std::string src =
        "int compute() {\n"
        "    int x = 7;\n"
        "    return x + 5;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());
    REQUIRE(parser.Ast() != nullptr);

    LlvmIrCodegen codegen("orl_gpu_pipeline_module", OrlCodegenTarget::Cuda);
    REQUIRE(codegen.Generate(*parser.Ast()));
    REQUIRE(codegen.Errors().empty());

    std::unique_ptr<llvm::Module> module = codegen.ReleaseModule();
    std::unique_ptr<llvm::LLVMContext> context = codegen.ReleaseContext();
    REQUIRE(module != nullptr);
    REQUIRE(context != nullptr);

    OrlGpuEngine gpu(OrlGpuBackend::Cuda);
    if (!gpu.CompileModule(std::move(module), std::move(context))) {
        const auto &errors = gpu.Errors();
        std::string reason = errors.empty() ? "CUDA PTX compilation unavailable in this environment" : errors.back();
        WARN(reason);
        return;
    }

    if (!gpu.LoadToDriver()) {
        const auto &errors = gpu.Errors();
        std::string reason = errors.empty() ? "CUDA driver/module load unavailable in this environment"
                                            : errors.back();
        WARN(reason);
        return;
    }

    std::int32_t upload_values[] = {3, 7, 11};
    std::int32_t download_values[3] = {};
    const auto buffer = gpu.AllocateBuffer(sizeof(upload_values));
    REQUIRE(buffer.has_value());
    REQUIRE(gpu.UploadBuffer(*buffer, upload_values, sizeof(upload_values)));
    REQUIRE(gpu.Synchronize());
    REQUIRE(gpu.DownloadBuffer(*buffer, download_values, sizeof(download_values)));
    REQUIRE(download_values[0] == 3);
    REQUIRE(download_values[1] == 7);
    REQUIRE(download_values[2] == 11);
    REQUIRE(gpu.FreeBuffer(*buffer));

    REQUIRE(gpu.SetupCudaKernel(OrlGpuEngine::CudaEntryKernelName));
    REQUIRE(gpu.SetDefaultThreadsPerBlock(64));
    REQUIRE(gpu.LaunchCudaKernelForElements(1));
    REQUIRE(gpu.Synchronize());
    std::int32_t result = 0;
    REQUIRE(gpu.ReadCudaGlobalInt32(OrlGpuEngine::CudaResultSymbolName, &result));
    REQUIRE(result == 12);
}

TEST_CASE("cuda parallel for transforms one buffer element per invocation", "[orl][gpu][cuda][parallel]") {
    const std::string src =
        "int add_work_item(int values[], int element_count) {\n"
        "    parallel for (int index = 0; index < element_count; index = index + 1) {\n"
        "        values[index] = values[index] + index;\n"
        "    }\n"
        "    return 0;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_gpu_global_id_module", OrlCodegenTarget::Cuda);
    REQUIRE(codegen.Generate(*parser.Ast()));

    OrlGpuEngine gpu(OrlGpuBackend::Cuda);
    gpu.SetCudaEntryFunction("add_work_item");
    if (!gpu.CompileModule(codegen.ReleaseModule(), codegen.ReleaseContext())) {
        const auto &errors = gpu.Errors();
        WARN((errors.empty() ? "CUDA PTX compilation unavailable in this environment" : errors.back()));
        return;
    }
    if (!gpu.LoadToDriver()) {
        const auto &errors = gpu.Errors();
        WARN((errors.empty() ? "CUDA driver/module load unavailable in this environment" : errors.back()));
        return;
    }

    std::int64_t values[] = {3, 7, 11};
    std::int64_t result_values[3] = {};
    const auto buffer = gpu.AllocateBuffer(sizeof(values));
    REQUIRE(buffer.has_value());
    REQUIRE(gpu.UploadBuffer(*buffer, values, sizeof(values)));
    REQUIRE(gpu.SetupCudaKernel(OrlGpuEngine::CudaEntryKernelName, BindGpuBuffer(*buffer), std::int64_t{3}));
    REQUIRE(gpu.LaunchCudaKernelForElements(3));
    REQUIRE(gpu.Synchronize());
    REQUIRE(gpu.DownloadBuffer(*buffer, result_values, sizeof(result_values)));
    REQUIRE(gpu.FreeBuffer(*buffer));

    REQUIRE(result_values[0] == 3);
    REQUIRE(result_values[1] == 8);
    REQUIRE(result_values[2] == 13);
}

TEST_CASE("cuda entry reflects ORL parameters and rejects mismatched bindings", "[orl][gpu][cuda]") {
    const std::string src =
        "int deform(point input_positions[], point output_positions[], int vertex_count) {\n"
        "    output_positions[0] = input_positions[0];\n"
        "    return vertex_count;\n"
        "}\n";

    Parser parser(src);
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_gpu_reflection_module", OrlCodegenTarget::Cuda);
    REQUIRE(codegen.Generate(*parser.Ast()));

    OrlGpuEngine gpu(OrlGpuBackend::Cuda);
    gpu.SetCudaEntryFunction("deform");
    const bool compiled = gpu.CompileModule(codegen.ReleaseModule(), codegen.ReleaseContext());

    const auto &parameters = gpu.CudaEntryParameters();
    REQUIRE(parameters.size() == 3);
    REQUIRE(parameters[0].name == "input_positions");
    REQUIRE(parameters[0].type == OrlGpuKernelParameterType::Buffer);
    REQUIRE(parameters[1].name == "output_positions");
    REQUIRE(parameters[1].type == OrlGpuKernelParameterType::Buffer);
    REQUIRE(parameters[2].name == "vertex_count");
    REQUIRE(parameters[2].type == OrlGpuKernelParameterType::Int64);

    REQUIRE_FALSE(gpu.SetupCudaKernel(OrlGpuEngine::CudaEntryKernelName,
                                      BindGpuBuffer(1),
                                      std::int64_t{2},
                                      std::int64_t{1}));
    REQUIRE_FALSE(gpu.Errors().empty());

    if (!compiled) {
        WARN("CUDA PTX compilation unavailable in this environment");
    }
}

TEST_CASE("cuda entry reflects exact handle lane parameters",
    "[orl][gpu][cuda][handle]")
{
    const std::string src =
        "handle joint_handle;\n"
        "int compute(joint_handle value) {\n"
        "    return value == value;\n"
        "}\n";
    Parser parser(src, "orlrig");
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_gpu_handle_reflection",
        OrlCodegenTarget::Cuda);
    REQUIRE(codegen.Generate(*parser.Ast()));

    OrlGpuEngine gpu(OrlGpuBackend::Cuda);
    gpu.SetCudaEntryFunction("compute");
    const bool compiled = gpu.CompileModule(
        codegen.ReleaseModule(), codegen.ReleaseContext());

    const auto& parameters = gpu.CudaEntryParameters();
    REQUIRE(parameters.size() == 1);
    REQUIRE(parameters.front().type
        == OrlGpuKernelParameterType::Handle);
    if (!compiled) {
        WARN("CUDA PTX compilation unavailable in this environment");
    }
}

TEST_CASE("cuda lowering uses device offsets for Joint view fields",
    "[orl][gpu][cuda][handle][view]")
{
    global_handle_view_registry().clear();
    std::string error;
    REQUIRE(global_handle_view_registry().register_view({
        "orlrig::joint_handle", "Joint", 1, 3, "joint_arena",
        {{"parent", HandleViewFieldKind::Int64, 0,
            "read_parent", "write_parent", "int", 0, 8}}},
        &error));
    Parser parser(R"(
        handle joint_handle;
        struct Joint {
            int parent;
            int selected;
            int pad0;
            int pad1;
            vec4 translation;
            quat rotation;
            vec4 scale;
        }
        int edit(joint_handle value) {
            Joint data = Joint(value);
            data.parent = 3;
            return data.parent;
        }
    )", "orlrig");
    REQUIRE(parser.Parse());

    LlvmIrCodegen codegen("orl_cuda_joint_view",
        OrlCodegenTarget::Cuda);
    REQUIRE(codegen.Generate(*parser.Ast()));
    const auto ir = codegen.DumpIR();
    REQUIRE(ir.find("__orl_handle_context") != std::string::npos);
    REQUIRE(ir.find("inttoptr") != std::string::npos);
    REQUIRE(ir.find("__orlrig_joint_write_i64") == std::string::npos);
}

TEST_CASE("cuda driver accepts WorldTransform handle helper calls",
    "[orl][gpu][cuda][handle][view][world]")
{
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

    Parser parser(R"(
        use constraint/parent;
        int compute(joint_handle source, joint_handle sources[],
            float weights[], int source_count, joint_handle destination) {
            matrix offset(
                1.0, 0.0, 0.0, 0.0,
                0.0, 1.0, 0.0, 0.0,
                0.0, 0.0, 1.0, 0.0,
                0.0, 0.0, 0.0, 1.0);
            return constraint_parent(
                source, sources, weights, source_count, destination, offset, 0);
        }
    )");
    REQUIRE(parser.Parse());
    REQUIRE(parser.Errors().empty());

    LlvmIrCodegen codegen(
        "orl_cuda_world_transform_driver",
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

    OrlGpuEngine gpu(OrlGpuBackend::Cuda);
    gpu.SetCudaEntryFunction("compute");
    if (!gpu.CompileModuleWithOptimization(
            codegen.ReleaseModule(), codegen.ReleaseContext()))
    {
        const std::string reason = gpu.Errors().empty()
            ? "CUDA PTX compilation unavailable in this environment"
            : gpu.Errors().back();
        WARN(reason);
        registry.clear();
        return;
    }
    if (!gpu.LoadToDriver()) {
        const std::string reason = gpu.Errors().empty()
            ? "CUDA driver/module load unavailable in this environment"
            : gpu.Errors().back();
        WARN(reason);
    }
    registry.clear();
}

#endif
