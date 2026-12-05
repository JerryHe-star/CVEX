// hv::Image 输出缓冲池（性能优化，可关闭）。
//
// 动机（2026-11-24 基准，见 doc/todo.md §F.2.1）：Windows 大块堆在释放后
// 会解提交，下一次大图输出（如 1024×1024）重新触碰会触发页错误；实测同一
// 拷贝循环写入“每次新建 1 MB”需 0.229 ms、写入复用缓冲仅 0.035 ms。
// HALCON 用内部内存池规避，本仓库通过安装一个 cv::MatAllocator（按 2 的
// 幂分档、>16 MB 按 4 MB 粒度分档、保留上限 256 MB）获得同样的效果，
// 对基于 cv::Mat 的所有算子生效。
//
// 开关：
//   · 环境变量 HV_NO_BUFFER_POOL=1 → 不安装池（退回 OpenCV 默认分配器）；
//   · 环境变量 HV_BUFFER_POOL_LIMIT_MB=n → 保留上限（默认 256 MB）；
//   · setImageBufferPoolLimit(n) → 运行期调整上限（0 = 不再保留新缓冲）。
#pragma once

#include <cstddef>

namespace hv {

/// 安装池分配器（幂等；Image::create 首次调用时会自动安装）。
void ensureImageBufferPool();

/// 池保留字节上限（默认 256 MB）。返回设置前的值。
size_t setImageBufferPoolLimit(size_t bytes);

/// 当前池中保留的字节数（诊断/基准用）。
size_t imageBufferPoolRetainedBytes();

} // namespace hv
