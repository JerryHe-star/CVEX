// 算子注册表：CLI（vision_ops）与 GUI（vision_gui）共用的算子定义与执行器。
//
// 设计目的：
//   · 一份参数定义同时驱动命令行、GUI 控件与 HALCON 对照器，避免三处漂移；
//   · 每个算子只依赖 vision_core，不依赖 HALCON；
//   · 输出统一为 Image / Region / XldCont / 文本，便于可视化与逐值对拍。
//
// 参数值一律用字符串保存，由 ParamSpec.kind 决定解析方式：
//   int / double / bool / enum / string
#pragma once

#include "hv_types.h"

#include <map>
#include <string>
#include <vector>

namespace vops {

/// 算子对输入的要求。
enum class InputKind
{
    Image,          // 只用图像
    Region,         // 只用区域（GUI 的“当前区域”；CLI 用 --mask）
    ImageAndRegion, // 图像 + 可选区域（无区域时用整幅图）
    Contour,        // 只用 XLD 轮廓（CLI 用 --contours，GUI 用上次输出）
    Regions         // 区域数组（GUI 用上次输出的多个 region；CLI 单 mask 退化为 1 个）
};

struct ParamSpec
{
    std::string name;    // 参数名（CLI --param name=value）
    std::string label;   // GUI 标签（中文）
    std::string kind;    // int | double | bool | enum | string
    std::string def;     // 默认值（字符串）
    std::string choices; // enum 的候选，逗号分隔
    std::string help;    // 悬停提示
};

struct OpSpec
{
    std::string id;       // 唯一 id，同时是 HALCON 对照的键
    std::string category; // 滤波器/边缘/线段/亚像素/区域/特征
    std::string title;    // 简短中文名
    InputKind input = InputKind::Image;
    std::vector<ParamSpec> params;
};

struct OpOutput
{
    bool ok = false;
    std::string error;

    std::vector<hv::Region> regions;
    std::vector<hv::XldCont> contours;
    std::vector<cv::Mat> images; // 图像类输出（CV_8U/CV_16S/CV_32F 等）
    std::vector<std::string> imageNames;

    std::string text;       // 关键结果（逐行 key = value）
    double ms = 0.0;        // 执行耗时
    size_t regionCount = 0; // regions.size()
    size_t contourCount = 0;
    size_t pointCount = 0; // 所有 XLD 点数
};

/// 全部算子（顺序固定，GUI 用它分组）。
const std::vector<OpSpec>& allOps();

/// 按 id 查找；找不到返回 nullptr。
const OpSpec* findOp(const std::string& id);

/// 参数默认值表（GUI 初始化、CLI 缺省）。
std::map<std::string, std::string> defaultParams(const OpSpec& spec);

/// 执行算子。currentRegion 仅在 spec.input 需要区域时使用；
/// hasRegion=false 表示“无当前区域”（区域类算子在 ImageAndRegion 下用整幅图，
/// Region 输入则返回错误）。currentContours 仅 Contour 输入使用。
/// currentRegions 用于 InputKind::Regions（可为空，此时退化为 [currentRegion]）。
OpOutput runOp(const std::string& id, const hv::Image& image,
               const hv::Region& currentRegion, bool hasRegion,
               const std::map<std::string, std::string>& params,
               const std::vector<hv::XldCont>& currentContours = {},
               const std::vector<hv::Region>& currentRegions = {});

// ---- 值解析（无效值时抛 std::invalid_argument，错误信息含参数名）

int parseInt(const std::map<std::string, std::string>& p, const std::string& name,
             int def);
double parseDouble(const std::map<std::string, std::string>& p,
                   const std::string& name, double def);
bool parseBool(const std::map<std::string, std::string>& p,
               const std::string& name, bool def);
std::string parseString(const std::map<std::string, std::string>& p,
                        const std::string& name, const std::string& def);

/// 分类名（GUI 左侧分组顺序）。
const std::vector<std::string>& categories();

} // namespace vops
