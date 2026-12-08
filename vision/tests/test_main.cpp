// vision_tests：视觉库（vision_core）的测试程序入口。
//
// 所有测试都只链接 vision_core，不依赖 HALCON；按 HALCON 分类提供子命令：
//   ps     photometric_stereo            （3D Reconstruction）
//   dff    depth_from_focus              （3D Reconstruction）
//   deriv  derivate_gauss / derivate_vector_field（Filters）
//   morph  morphology 算子               （Morphology）
#include "test_cli.h"
#include "bench_cli.h"

#include <cstdio>
#include <cstring>
#include <string>

namespace {

void usage()
{
    std::printf(
        "vision_tests <command> [options]\n"
        "\n"
        "  ps        photometric_stereo (3D Reconstruction)\n"
        "  dff       depth_from_focus (3D Reconstruction)\n"
        "  deriv     derivate_gauss / derivate_vector_field (Filters)\n"
        "  morph     morphology operators (Morphology)\n"
        "  types     core data structures: Region / Image / XldCont\n"
        "  region    region primitives + shape_trans\n"
        "  simple    simple operator batch (25 ops) vs HALCON goldens\n"
        "  selftest  same as `morph --selftest`\n"
        "\n"
        "Run `vision_tests <command>` without options for command help.\n"
        "Outputs are PSR1 / PNG / text; no HALCON runtime is required.\n");
}

} // namespace

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        usage();
        return 2;
    }

    const std::string cmd = argv[1];
    if (cmd == "ps" || cmd == "photometric_stereo")
        return runPhotometricStereoCli(argc - 1, argv + 1);
    if (cmd == "dff" || cmd == "depth_from_focus")
        return runDffCli(argc - 1, argv + 1);
    if (cmd == "deriv" || cmd == "derivatives")
        return runDerivCli(argc - 1, argv + 1);
    if (cmd == "morph" || cmd == "morphology")
        return runMorphCli(argc - 1, argv + 1);
    if (cmd == "types" || cmd == "core")
        return runCoreTypesCli(argc - 1, argv + 1);
    if (cmd == "region" || cmd == "shape_trans")
        return runRegionCli(argc - 1, argv + 1);
    if (cmd == "simple")
        return runSimpleOpsTest(argc - 1, argv + 1);
    if (cmd == "metrology")
        return runMetrologyTest(argc - 1, argv + 1);
    if (cmd == "bench")
        return runBenchCli(argc - 1, argv + 1);
    if (cmd == "selftest")
    {
        char name[] = "morph";
        char opt[] = "--selftest";
        char* args[] = {name, opt, nullptr};
        return runMorphCli(2, args);
    }

    std::fprintf(stderr, "unknown command: %s\n", cmd.c_str());
    usage();
    return 2;
}
