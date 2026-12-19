// 匹配模型管理层算子回归：
//   clear_/get_/set_shape_model_origin、get_shape_model_params、
//   clear_/get_/set_ncc_model_origin、get_ncc_model_params。
// 通过 vision_ops_core 的算子执行器走与 CLI/GUI 相同的句柄 store 路径。
#include "ops_registry.h"
#include "hv_types.h"

#include <cmath>
#include <cstdio>
#include <map>
#include <string>

namespace {

int failCount = 0;
int checks = 0;

void expect(bool cond, const char* msg)
{
    ++checks;
    if (!cond)
    {
        std::printf("FAIL %s\n", msg);
        ++failCount;
    }
}

bool contains(const std::string& text, const std::string& needle)
{
    return text.find(needle) != std::string::npos;
}

// 读取 "key = value" 行（首行匹配）。
bool readNumber(const std::string& text, const std::string& key, double& value)
{
    const std::string prefix = key + " = ";
    size_t pos = text.find(prefix);
    if (pos == std::string::npos)
        return false;
    pos += prefix.size();
    size_t end = text.find('\n', pos);
    const std::string s = text.substr(pos, end - pos);
    try
    {
        value = std::stod(s);
    }
    catch (const std::exception&)
    {
        return false;
    }
    return true;
}

vops::OpOutput run(const std::string& id, const hv::Image& image,
                   const std::map<std::string, std::string>& params)
{
    return vops::runOp(id, image, hv::Region(), false, params);
}

std::map<std::string, std::string>
paramsFor(const std::string& id)
{
    return vops::defaultParams(*vops::findOp(id));
}

void expectNear(const vops::OpOutput& out, const std::string& key,
                double expected, const char* msg)
{
    double v = 0.0;
    expect(out.ok && readNumber(out.text, key, v) &&
               std::fabs(v - expected) < 1e-6,
           msg);
}

} // namespace

int main()
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, 128, 128, true);
    cv::Mat m = img.plane0();
    m.setTo(cv::Scalar(30));
    m(cv::Rect(35, 40, 51, 41)).setTo(cv::Scalar(200));

    // ---- shape model ----
    {
        auto p = paramsFor("create_shape_model");
        p["num_levels"] = "3";
        p["angle_start"] = "0";
        p["angle_extent"] = "0.5";
        p["angle_step"] = "0.1";
        p["optimization"] = "none";
        p["metric"] = "use_polarity";
        p["auto_contrast"] = "false";
        p["contrast_low"] = "10";
        p["contrast_high"] = "10";
        p["min_contrast"] = "5";
        const vops::OpOutput created = run("create_shape_model", img, p);
        expect(created.ok, "create_shape_model");

        vops::OpOutput out = run("get_shape_model_origin", img,
                                 paramsFor("get_shape_model_origin"));
        expectNear(out, "row", 0.0, "shape default origin row");
        expectNear(out, "column", 0.0, "shape default origin column");

        p = paramsFor("set_shape_model_origin");
        p["row"] = "10";
        p["column"] = "20";
        out = run("set_shape_model_origin", img, p);
        expect(out.ok, "set_shape_model_origin");
        out = run("get_shape_model_origin", img,
                  paramsFor("get_shape_model_origin"));
        expectNear(out, "row", 10.0, "shape set origin row");
        expectNear(out, "column", 20.0, "shape set origin column");

        out = run("get_shape_model_params", img,
                  paramsFor("get_shape_model_params"));
        expect(out.ok && contains(out.text, "num_levels = ") &&
                   contains(out.text, "angle_start = ") &&
                   contains(out.text, "angle_extent = ") &&
                   contains(out.text, "angle_step = ") &&
                   contains(out.text, "scale_min = ") &&
                   contains(out.text, "metric = use_polarity"),
               "get_shape_model_params fields");
        double pv = 0.0;
        expect(out.ok && readNumber(out.text, "angle_start", pv) &&
                   std::fabs(pv - 0.0) < 1e-9,
               "shape param angle_start");
        expect(out.ok && readNumber(out.text, "angle_extent", pv) &&
                   std::fabs(pv - 0.5) < 1e-9,
               "shape param angle_extent");
        expect(out.ok && readNumber(out.text, "angle_step", pv) &&
                   std::fabs(pv - 0.1) < 1e-9,
               "shape param angle_step");
        expect(out.ok && readNumber(out.text, "scale_min", pv) &&
                   std::fabs(pv - 1.0) < 1e-9,
               "shape param scale_min");
        expect(out.ok && readNumber(out.text, "scale_max", pv) &&
                   std::fabs(pv - 1.0) < 1e-9,
               "shape param scale_max");
        expect(out.ok && readNumber(out.text, "scale_step", pv) &&
                   std::fabs(pv - 0.0) < 1e-9,
               "shape param scale_step");
        expect(out.ok && readNumber(out.text, "num_levels", pv) &&
                   (int)pv == 3,
               "shape param num_levels");

        out = run("clear_shape_model", img, paramsFor("clear_shape_model"));
        expect(out.ok, "clear_shape_model");
        out = run("get_shape_model_origin", img,
                  paramsFor("get_shape_model_origin"));
        expect(!out.ok, "get_shape_model_origin after clear");
    }

    // ---- NCC model ----
    {
        auto p = paramsFor("create_ncc_model");
        p["num_levels"] = "3";
        p["angle_start"] = "0";
        p["angle_extent"] = "0.5";
        p["angle_step"] = "0.1";
        p["metric"] = "use_polarity";
        const vops::OpOutput created = run("create_ncc_model", img, p);
        expect(created.ok, "create_ncc_model");

        vops::OpOutput out = run("get_ncc_model_origin", img,
                                 paramsFor("get_ncc_model_origin"));
        expectNear(out, "row", 0.0, "ncc default origin row");
        expectNear(out, "column", 0.0, "ncc default origin column");

        p = paramsFor("set_ncc_model_origin");
        p["row"] = "12.5";
        p["column"] = "-3.25";
        out = run("set_ncc_model_origin", img, p);
        expect(out.ok, "set_ncc_model_origin");
        out = run("get_ncc_model_origin", img,
                  paramsFor("get_ncc_model_origin"));
        expectNear(out, "row", 12.5, "ncc set origin row");
        expectNear(out, "column", -3.25, "ncc set origin column");

        out = run("get_ncc_model_params", img,
                  paramsFor("get_ncc_model_params"));
        expect(out.ok && contains(out.text, "num_levels = ") &&
                   contains(out.text, "angle_start = ") &&
                   contains(out.text, "angle_step = ") &&
                   contains(out.text, "metric = use_polarity"),
               "get_ncc_model_params fields");
        double pv = 0.0;
        expect(out.ok && readNumber(out.text, "angle_start", pv) &&
                   std::fabs(pv - 0.0) < 1e-9,
               "ncc param angle_start");
        expect(out.ok && readNumber(out.text, "angle_extent", pv) &&
                   std::fabs(pv - 0.5) < 1e-9,
               "ncc param angle_extent");
        expect(out.ok && readNumber(out.text, "angle_step", pv) &&
                   std::fabs(pv - 0.1) < 1e-9,
               "ncc param angle_step");
        expect(out.ok && readNumber(out.text, "num_levels", pv) &&
                   (int)pv == 3,
               "ncc param num_levels");

        out = run("clear_ncc_model", img, paramsFor("clear_ncc_model"));
        expect(out.ok, "clear_ncc_model");
        out = run("get_ncc_model_origin", img,
                  paramsFor("get_ncc_model_origin"));
        expect(!out.ok, "get_ncc_model_origin after clear");
    }

    // ---- plural shape / NCC finders ----
    {
        double h1 = 0.0, h2 = 0.0;
        auto p = paramsFor("create_shape_model");
        p["num_levels"] = "3";
        p["angle_start"] = "0";
        p["angle_extent"] = "0.5";
        p["angle_step"] = "0.1";
        p["optimization"] = "none";
        p["metric"] = "use_polarity";
        p["auto_contrast"] = "false";
        p["contrast_low"] = "10";
        p["contrast_high"] = "10";
        p["min_contrast"] = "5";
        vops::OpOutput created = run("create_shape_model", img, p);
        expect(created.ok && readNumber(created.text, "handle", h1),
               "create plural shape model 1");
        created = run("create_shape_model", img, p);
        expect(created.ok && readNumber(created.text, "handle", h2),
               "create plural shape model 2");

        p = paramsFor("find_shape_models");
        p["handles"] = std::to_string((int)h1) + "," +
                       std::to_string((int)h2);
        p["angle_start"] = "0";
        p["angle_extent"] = "0.5";
        p["min_score"] = "0.5";
        p["num_matches"] = "1";
        vops::OpOutput out = run("find_shape_models", img, p);
        double matches = -1.0;
        expect(out.ok && readNumber(out.text, "models", matches) &&
                   (int)matches == 2,
               "find_shape_models model count");
        expect(out.ok && readNumber(out.text, "matches", matches) &&
                   (int)matches == 1,
               "find_shape_models global NumMatches=1");
        p["num_matches"] = "2";
        out = run("find_shape_models", img, p);
        expect(out.ok && readNumber(out.text, "matches", matches) &&
                   (int)matches == 2,
               "find_shape_models global NumMatches=2");
        double mi0 = -1.0, mi1 = -1.0;
        expect(out.ok && readNumber(out.text, "match[0].model_index", mi0) &&
                   readNumber(out.text, "match[1].model_index", mi1) &&
                   ((int)mi0 == 0 || (int)mi0 == 1) &&
                   ((int)mi1 == 0 || (int)mi1 == 1) && mi0 != mi1,
               "find_shape_models returns model indices");
        run("clear_shape_model", img, paramsFor("clear_shape_model"));
        run("clear_shape_model", img, paramsFor("clear_shape_model"));
    }
    {
        double h1 = 0.0, h2 = 0.0;
        auto p = paramsFor("create_scaled_shape_model");
        p["num_levels"] = "2";
        p["angle_start"] = "0";
        p["angle_extent"] = "0.2";
        p["angle_step"] = "0.1";
        p["scale_min"] = "0.9";
        p["scale_max"] = "1.1";
        p["scale_step"] = "0.1";
        p["optimization"] = "none";
        p["metric"] = "use_polarity";
        p["auto_contrast"] = "false";
        p["contrast_low"] = "10";
        p["contrast_high"] = "10";
        p["min_contrast"] = "5";
        vops::OpOutput created = run("create_scaled_shape_model", img, p);
        expect(created.ok && readNumber(created.text, "handle", h1),
               "create plural scaled shape model 1");
        created = run("create_scaled_shape_model", img, p);
        expect(created.ok && readNumber(created.text, "handle", h2),
               "create plural scaled shape model 2");
        p = paramsFor("find_scaled_shape_models");
        p["handles"] = std::to_string((int)h1) + "," +
                       std::to_string((int)h2);
        p["angle_start"] = "0";
        p["angle_extent"] = "0.2";
        p["scale_min"] = "1";
        p["scale_max"] = "1";
        p["min_score"] = "0.5";
        p["num_matches"] = "1";
        vops::OpOutput out = run("find_scaled_shape_models", img, p);
        double matches = -1.0;
        expect(out.ok && readNumber(out.text, "matches", matches) &&
                   (int)matches == 1,
               "find_scaled_shape_models global NumMatches=1");
        p["num_matches"] = "2";
        out = run("find_scaled_shape_models", img, p);
        expect(out.ok && readNumber(out.text, "matches", matches) &&
                   (int)matches == 2,
               "find_scaled_shape_models global NumMatches=2");
        run("clear_shape_model", img, paramsFor("clear_shape_model"));
        run("clear_shape_model", img, paramsFor("clear_shape_model"));
    }
    {
        double h1 = 0.0, h2 = 0.0;
        auto p = paramsFor("create_aniso_shape_model");
        p["num_levels"] = "2";
        p["angle_start"] = "0";
        p["angle_extent"] = "0.2";
        p["angle_step"] = "0.1";
        p["scale_row_min"] = "0.9";
        p["scale_row_max"] = "1.1";
        p["scale_row_step"] = "0.1";
        p["scale_col_min"] = "0.9";
        p["scale_col_max"] = "1.1";
        p["scale_col_step"] = "0.1";
        p["optimization"] = "none";
        p["metric"] = "use_polarity";
        p["auto_contrast"] = "false";
        p["contrast_low"] = "10";
        p["contrast_high"] = "10";
        p["min_contrast"] = "5";
        vops::OpOutput created = run("create_aniso_shape_model", img, p);
        expect(created.ok && readNumber(created.text, "handle", h1),
               "create plural aniso shape model 1");
        created = run("create_aniso_shape_model", img, p);
        expect(created.ok && readNumber(created.text, "handle", h2),
               "create plural aniso shape model 2");
        p = paramsFor("find_aniso_shape_models");
        p["handles"] = std::to_string((int)h1) + "," +
                       std::to_string((int)h2);
        p["angle_start"] = "0";
        p["angle_extent"] = "0.2";
        p["scale_row_min"] = "1";
        p["scale_row_max"] = "1";
        p["scale_col_min"] = "1";
        p["scale_col_max"] = "1";
        p["min_score"] = "0.5";
        p["num_matches"] = "1";
        vops::OpOutput out = run("find_aniso_shape_models", img, p);
        double matches = -1.0;
        expect(out.ok && readNumber(out.text, "matches", matches) &&
                   (int)matches == 1,
               "find_aniso_shape_models global NumMatches=1");
        p["num_matches"] = "2";
        out = run("find_aniso_shape_models", img, p);
        expect(out.ok && readNumber(out.text, "matches", matches) &&
                   (int)matches == 2,
               "find_aniso_shape_models global NumMatches=2");
        run("clear_shape_model", img, paramsFor("clear_shape_model"));
        run("clear_shape_model", img, paramsFor("clear_shape_model"));
    }
    {
        double h1 = 0.0, h2 = 0.0;
        auto p = paramsFor("create_ncc_model");
        p["num_levels"] = "3";
        p["angle_start"] = "0";
        p["angle_extent"] = "0.5";
        p["angle_step"] = "0.1";
        p["metric"] = "use_polarity";
        vops::OpOutput created = run("create_ncc_model", img, p);
        expect(created.ok && readNumber(created.text, "handle", h1),
               "create plural NCC model 1");
        created = run("create_ncc_model", img, p);
        expect(created.ok && readNumber(created.text, "handle", h2),
               "create plural NCC model 2");

        p = paramsFor("find_ncc_models");
        p["handles"] = std::to_string((int)h1) + "," +
                       std::to_string((int)h2);
        p["angle_start"] = "0";
        p["angle_extent"] = "0.5";
        p["min_score"] = "0.5";
        p["num_matches"] = "1";
        vops::OpOutput out = run("find_ncc_models", img, p);
        double matches = -1.0;
        expect(out.ok && readNumber(out.text, "models", matches) &&
                   (int)matches == 2,
               "find_ncc_models model count");
        expect(out.ok && readNumber(out.text, "matches", matches) &&
                   (int)matches == 1,
               "find_ncc_models global NumMatches=1");
        p["num_matches"] = "2";
        out = run("find_ncc_models", img, p);
        expect(out.ok && readNumber(out.text, "matches", matches) &&
                   (int)matches == 2,
               "find_ncc_models global NumMatches=2");
        double mi0 = -1.0, mi1 = -1.0;
        expect(out.ok && readNumber(out.text, "match[0].model_index", mi0) &&
                   readNumber(out.text, "match[1].model_index", mi1) &&
                   ((int)mi0 == 0 || (int)mi0 == 1) &&
                   ((int)mi1 == 0 || (int)mi1 == 1) && mi0 != mi1,
               "find_ncc_models returns model indices");
        run("clear_ncc_model", img, paramsFor("clear_ncc_model"));
        run("clear_ncc_model", img, paramsFor("clear_ncc_model"));
    }

    std::printf("ops-model-manage: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
