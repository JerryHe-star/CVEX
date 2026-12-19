// HALCON 20.11 Transformations/2D hom_mat2d 回归。
#include "hom_mat2d.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

const double kPi = 3.14159265358979323846;

bool near(double got, double want)
{
    return std::fabs(got - want) <= 1e-7 * std::max(1.0, std::fabs(want));
}

std::string dataPath(const std::string& name)
{
    return std::string(VISION_SOURCE_DIR) + "/tests/data/" + name;
}

} // namespace

int runHomMat2dTest(int, char**)
{
    std::ifstream in(dataPath("halcon_hom_mat2d_golden.txt").c_str());
    if (!in)
    {
        std::printf("FAIL cannot open hom_mat2d golden\n");
        return 1;
    }
    std::map<std::string, std::vector<double>> golden;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string name;
        if (!(ls >> name))
            continue;
        std::vector<double> v;
        double x = 0.0;
        while (ls >> x)
            v.push_back(x);
        golden[name] = v;
    }

    const std::vector<double> I = hv::homMat2dIdentity();
    const std::vector<double> rot = hv::homMat2dRotate(I, 0.3, 0.0, 0.0);
    const std::vector<double> base = hv::homMat2dTranslate(rot, 5.0, 7.0);
    const std::vector<double> reflI =
        hv::homMat2dReflect(I, 0.0, 0.0, 0.0, 1.0);
    const std::vector<double> reflH =
        hv::homMat2dReflect(I, 0.0, 0.0, 1.0, 0.0);
    const std::vector<double> scaleI = hv::homMat2dScale(I, 2.0, 3.0, 0.0, 0.0);
    const std::vector<double> slantXI = hv::homMat2dSlant(I, 0.2, "x", 0.0, 0.0);
    const std::vector<double> slantYI = hv::homMat2dSlant(I, 0.2, "y", 0.0, 0.0);
    const std::vector<double> baseSlantX =
        hv::homMat2dCompose(base, slantXI);
    const std::vector<double> miscM =
        hv::homMat2dReflect(base, 10.0, 20.0, 10.0, 30.0);
    const std::vector<double> transI =
        hv::homMat2dTranslate(I, 10.0, 20.0);

    for (const auto& kv : golden)
    {
        const std::string& label = kv.first;
        const std::vector<double>& want = kv.second;
        std::vector<double> got;
        try
        {
            if (label == "identity")
                got = I;
            else if (label == "base")
                got = base;
            else if (label == "translate_global_base_10_20")
                got = hv::homMat2dTranslate(base, 10.0, 20.0, false);
            else if (label == "translate_local_base_10_20")
                got = hv::homMat2dTranslate(base, 10.0, 20.0, true);
            else if (label == "rotate_global_base_0.5_0_0")
                got = hv::homMat2dRotate(base, 0.5, 0.0, 0.0, false);
            else if (label == "rotate_global_base_0.5_10_20")
                got = hv::homMat2dRotate(base, 0.5, 10.0, 20.0, false);
            else if (label == "rotate_local_base_0.5")
                got = hv::homMat2dRotate(base, 0.5, 0.0, 0.0, true);
            else if (label == "scale_global_base_2_3_0_0")
                got = hv::homMat2dScale(base, 2.0, 3.0, 0.0, 0.0, false);
            else if (label == "scale_global_base_2_3_10_20")
                got = hv::homMat2dScale(base, 2.0, 3.0, 10.0, 20.0, false);
            else if (label == "scale_local_base_2_3")
                got = hv::homMat2dScale(base, 2.0, 3.0, 0.0, 0.0, true);
            else if (label == "slant_global_base_0.2_x_0_0")
                got = hv::homMat2dSlant(base, 0.2, "x", 0.0, 0.0, false);
            else if (label == "slant_local_base_0.2_x")
                got = hv::homMat2dSlant(base, 0.2, "x", 0.0, 0.0, true);
            else if (label == "slant_local_base_0.2_y")
                got = hv::homMat2dSlant(base, 0.2, "y", 0.0, 0.0, true);
            else if (label == "reflect_global_base_0_0_0_1")
                got = hv::homMat2dReflect(base, 0.0, 0.0, 0.0, 1.0, false);
            else if (label == "reflect_local_base_0_1")
                got = hv::homMat2dReflect(base, 0.0, 1.0, 0.0, 0.0, true);
            else if (label == "reflect_global_base_10_20_10_30")
                got = miscM;
            else if (label == "compose_base_rot")
                got = hv::homMat2dCompose(base, rot);
            else if (label == "invert_base")
                got = hv::homMat2dInvert(base);
            else if (label == "transpose_base")
                got = hv::homMat2dTranspose(base);
            else if (label == "determinant_base")
                got = {hv::homMat2dDeterminant(base)};
            else if (label == "affine_par_base")
                got = hv::homMat2dToAffinePar(base);
            else if (label == "affine_par_identity")
                got = hv::homMat2dToAffinePar(I);
            else if (label == "affine_par_rot")
                got = hv::homMat2dToAffinePar(rot);
            else if (label == "affine_par_rot_again")
                got = hv::homMat2dToAffinePar(rot);
            else if (label == "affine_par_scale")
                got = hv::homMat2dToAffinePar(scaleI);
            else if (label == "affine_par_slant_x")
                got = hv::homMat2dToAffinePar(slantXI);
            else if (label == "slant_identity_0.2_y_0_0")
                got = slantYI;
            else if (label == "affine_par_slant_y")
                got = hv::homMat2dToAffinePar(slantYI);
            else if (label == "affine_par_reflect")
                got = hv::homMat2dToAffinePar(reflI);
            else if (label == "affine_par_reflect_h")
                got = hv::homMat2dToAffinePar(reflH);
            else if (label == "compose_base_slant_x")
                got = baseSlantX;
            else if (label == "affine_par_base_slant_x")
                got = hv::homMat2dToAffinePar(baseSlantX);
            else if (label == "affine_point_base_1_2")
                got = hv::affineTransPoint2d(base, 1.0, 2.0);
            else if (label == "affine_point_identity_1_2")
                got = hv::affineTransPoint2d(I, 1.0, 2.0);
            else if (label == "affine_point_reflect_1_2")
                got = hv::affineTransPoint2d(reflI, 1.0, 2.0);
            else if (label == "affine_pixel_base_1_2")
                got = hv::affineTransPixel(base, 1.0, 2.0);
            else if (label == "affine_pixel_identity_1_2")
                got = hv::affineTransPixel(I, 1.0, 2.0);
            else if (label == "affine_pixel_misc_1_2")
                got = hv::affineTransPixel(miscM, 1.0, 2.0);
            else if (label == "affine_pixel_translate_1_2")
                got = hv::affineTransPixel(transI, 1.0, 2.0);
            else
            {
                std::printf("WARN unhandled golden label %s\n", label.c_str());
                continue;
            }
        }
        catch (const std::exception& e)
        {
            std::printf("FAIL %s exception: %s\n", label.c_str(), e.what());
            ++failCount;
            continue;
        }
        ++checks;
        bool ok = got.size() == want.size();
        if (ok)
            for (size_t i = 0; i < got.size(); ++i)
                if (!near(got[i], want[i]))
                {
                    ok = false;
                    break;
                }
        if (!ok)
        {
            std::printf("FAIL %s: got %zu want %zu\n", label.c_str(),
                        got.size(), want.size());
            for (size_t i = 0; i < got.size() && i < want.size(); ++i)
                if (!near(got[i], want[i]))
                    std::printf("  [%zu] got %.12g want %.12g\n", i, got[i],
                                want[i]);
            ++failCount;
        }
    }

    // Degenerate reflection axis must be rejected.
    ++checks;
    try
    {
        hv::homMat2dReflect(I, 0.0, 0.0, 0.0, 0.0);
        std::printf("FAIL degenerate reflection accepted\n");
        ++failCount;
    }
    catch (const std::exception&)
    {
    }

    std::printf("hom-mat2d: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
