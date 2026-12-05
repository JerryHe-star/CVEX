// vision_tests bench 子命令入口（sobel_amp / intensity 吞吐基准）。
#pragma once

/// `vision_tests bench [--w N] [--h N] [--iters N] [--op all|sobel|intensity]`
int runBenchCli(int argc, char** argv);
