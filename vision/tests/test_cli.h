// vision_tests 的子命令入口声明。
//
// 每个函数保持 `(argc, argv)` 形式，argv[0] 为子命令名；
// 具体参数由各子命令自行解析（与原来的独立工具命令行兼容）。
#pragma once

int runPhotometricStereoCli(int argc, char** argv); // ps
int runDffCli(int argc, char** argv);               // dff
int runDerivCli(int argc, char** argv);             // deriv
int runMorphCli(int argc, char** argv);             // morph
int runCoreTypesCli(int argc, char** argv);         // types / core
int runRegionCli(int argc, char** argv);            // region
int runSimpleOpsTest(int argc, char** argv);        // simple（25 个简单算子）
int runMetrologyTest(int argc, char** argv);        // metrology（2D Metrology）
int regionOps2GoldenTest();                          // region 子命令内部调用
int regionContourGoldenTest();                       // region 子命令内部调用
