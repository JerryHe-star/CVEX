// vision_compare 子命令入口（HALCON 20.11 对照器）。
#pragma once

/// `vision_compare [--input img] [--w N] [--h N] [--iters N]
///                  [--out report.md] [--only op,...] [--halcon-1t]`
int runCompareCli(int argc, char** argv);
