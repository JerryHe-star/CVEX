// 亚像素精修：把 cuda_icp 的 CPU ICP 包成一个 pimpl 类。
//
// 这一层存在的唯一目的是把 cuda_icp 的全局类型（match::icp::Vec2f / match::icp::Mat3x3f / vec<>）
// 挡在 shape_model_internal.h 的使用者之外 —— 那些类型定义在全局命名空间里，
// 直接 include 会把它们带进调用方的 TU。
//
// 算法与 origin/subpixel 分支 test.cpp 的用法一致：
//   - scene 侧：init_Scene_edge_cpu 对搜索图做 Canny + facet 模型求亚像素边缘
//   - 每个候选：把模板的 level-0 特征平移到当前整像素位姿当作 model_pcd，
//     求一个 3 自由度（dx, dy, dtheta）的点到切平面 ICP
//   - 精修角 = 初始角 + (-asin(R[1][0]))
// scene 与候选数无关，所以在这里缓存，一次 Find 只建一次。

#include "shape_model_internal.h"

#include "cuda_icp/icp.h"

#include <cmath>
#include <stdexcept>

namespace match {
namespace detail {

struct IcpScene::Impl
{
    match::icp::Scene_edge scene;
    std::vector<match::icp::Vec2f> pcd_buffer;      // scene 只持裸指针，buffer 必须活得比它久
    std::vector<match::icp::Vec2f> normal_buffer;
};

IcpScene::IcpScene(const cv::Mat& canvas)
    : impl_(new Impl)
{
    if (canvas.empty())
        throw std::invalid_argument("IcpScene: empty image");

    impl_->scene.init_Scene_edge_cpu(canvas, impl_->pcd_buffer, impl_->normal_buffer);
}

IcpScene::~IcpScene() = default;

IcpRefineResult IcpScene::refine(const std::vector<cv::Point2f>& modelPoints,
                                 double pivot_x, double pivot_y) const
{
    IcpRefineResult out;
    if (modelPoints.empty())
        return out;

    std::vector<match::icp::Vec2f> model_pcd(modelPoints.size());
    for (size_t i = 0; i < modelPoints.size(); ++i)
    {
        model_pcd[i].x = modelPoints[i].x;
        model_pcd[i].y = modelPoints[i].y;
    }

    const match::icp::RegistrationResult r =
        match::icp::ICP2D_Point2Plane_cpu(model_pcd, impl_->scene);

    const match::icp::Mat3x3f& t = r.transformation_;
    if (!std::isfinite(t[0][0]) || !std::isfinite(t[1][0]) ||
        !std::isfinite(t[0][2]) || !std::isfinite(t[1][2]))
        return out;

    // 与 test.cpp 一致：R = [[cos, sin, tx], [-sin, cos, ty]]，所以 dtheta = -asin(R[1][0])
    out.dangle_rad = -std::asin(std::max(-1.0, std::min(1.0, (double)t[1][0])));
    out.pivot_x = t[0][0] * pivot_x + t[0][1] * pivot_y + t[0][2];
    out.pivot_y = t[1][0] * pivot_x + t[1][1] * pivot_y + t[1][2];
    out.fitness = r.fitness_;
    out.rmse = r.inlier_rmse_;
    out.ok = true;
    return out;
}

} // namespace detail
} // namespace match
