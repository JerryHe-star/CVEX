#include "buffer_pool.h"

#include <opencv2/core.hpp>

#include <cstdlib>
#include <map>
#include <mutex>
#include <vector>

namespace hv {

namespace {

// 只对 >= 64 KB 的块做复用（小图分配本来就便宜，池化收益小于管理开销）。
constexpr size_t kMinBucket = 64u << 10;
constexpr size_t kMaxPerBucket = 8; // 每档最多保留的缓冲数

std::mutex g_mu;
std::map<size_t, std::vector<unsigned char*>> g_free;
size_t g_retained = 0;
size_t g_limit = 256u << 20;

size_t bucketSize(size_t n)
{
    // 小/中等块按 2 的幂分档；超大块（>16 MB）按 4 MB 粒度，避免 65 MB
    // 的整图输出被放大成 128 MB 档而无法复用。
    if (n > (16u << 20))
    {
        const size_t step = 4u << 20;
        return (n + step - 1) / step * step;
    }
    size_t b = kMinBucket;
    while (b < n)
        b <<= 1;
    return b;
}

void releaseAllLocked()
{
    for (auto& kv : g_free)
        for (unsigned char* p : kv.second)
            cv::fastFree(p);
    g_free.clear();
    g_retained = 0;
}

class PooledAllocator CV_FINAL : public cv::MatAllocator
{
public:
    cv::UMatData* allocate(int dims, const int* sizes, int type, void* data0,
                           size_t* step, cv::AccessFlag,
                           cv::UMatUsageFlags) const CV_OVERRIDE
    {
        size_t total = CV_ELEM_SIZE(type);
        for (int i = dims - 1; i >= 0; --i)
        {
            if (step)
            {
                if (data0 && step[i] != cv::Mat::AUTO_STEP)
                {
                    if (total <= step[i])
                        total = step[i];
                }
                else
                {
                    step[i] = total;
                }
            }
            total *= (size_t)sizes[i];
        }
        unsigned char* data = nullptr;
        size_t bucket = 0;
        if (data0)
        {
            data = (unsigned char*)data0;
        }
        else
        {
            bucket = bucketSize(total);
            {
                std::lock_guard<std::mutex> lk(g_mu);
                auto it = g_free.find(bucket);
                if (it != g_free.end() && !it->second.empty())
                {
                    data = it->second.back();
                    it->second.pop_back();
                    g_retained -= bucket;
                }
            }
            if (!data)
                data = (unsigned char*)cv::fastMalloc(bucket);
        }
        cv::UMatData* u = new cv::UMatData(this);
        u->data = u->origdata = data;
        u->size = total;
        u->userdata = (void*)bucket; // 0 = 用户提供内存
        if (data0)
            u->flags = (cv::UMatData::MemoryFlag)(
                u->flags | cv::UMatData::USER_ALLOCATED);
        return u;
    }

    bool allocate(cv::UMatData*, cv::AccessFlag,
                  cv::UMatUsageFlags) const CV_OVERRIDE
    {
        return true;
    }

    void deallocate(cv::UMatData* u) const CV_OVERRIDE
    {
        if (!u)
            return;
        if (!(u->flags & cv::UMatData::USER_ALLOCATED) && u->origdata)
        {
            const size_t bucket = (size_t)u->userdata;
            bool stored = false;
            if (bucket >= kMinBucket)
            {
                std::lock_guard<std::mutex> lk(g_mu);
                std::vector<unsigned char*>& v = g_free[bucket];
                if (g_retained + bucket <= g_limit &&
                    v.size() < kMaxPerBucket)
                {
                    v.push_back(u->origdata);
                    g_retained += bucket;
                    stored = true;
                }
            }
            if (!stored)
                cv::fastFree(u->origdata);
            u->origdata = nullptr;
        }
        delete u;
    }
};

} // namespace

void ensureImageBufferPool()
{
    static std::once_flag once;
    std::call_once(once, [] {
        if (std::getenv("HV_NO_BUFFER_POOL"))
            return;
        if (const char* lim = std::getenv("HV_BUFFER_POOL_LIMIT_MB"))
        {
            const long mb = std::atol(lim);
            if (mb >= 0)
            {
                std::lock_guard<std::mutex> lk(g_mu);
                g_limit = (size_t)mb << 20;
            }
        }
        cv::Mat::setDefaultAllocator(new PooledAllocator());
    });
}

size_t setImageBufferPoolLimit(size_t bytes)
{
    std::lock_guard<std::mutex> lk(g_mu);
    const size_t old = g_limit;
    g_limit = bytes;
    if (g_retained > g_limit)
        releaseAllLocked();
    return old;
}

size_t imageBufferPoolRetainedBytes()
{
    std::lock_guard<std::mutex> lk(g_mu);
    return g_retained;
}

} // namespace hv
