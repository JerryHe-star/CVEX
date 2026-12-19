// HALCON 20.11 get_polygon_xld / get_lines_xld 回归。
#include "hv_types.h"
#include "xld_access.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

bool close(double a, double b)
{
    return std::fabs(a - b) <= 1e-5 * std::max(1.0, std::fabs(b));
}

struct P
{
    float r, c, len, phi;
};
struct L
{
    float br, bc, er, ec, len, phi;
};
struct Case
{
    std::string name;
    std::vector<P> p;
    std::vector<L> l;
};

} // namespace

int runGetPolygonXldTest(int, char**)
{
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_get_polygon_xld_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open get_polygon_xld golden\n");
        return 1;
    }
    std::vector<Case> cases;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        if (line.rfind("case ", 0) == 0)
        {
            std::istringstream ls(line);
            std::string tag, name;
            int np = 0, nl = 0;
            ls >> tag >> name >> np >> nl;
            Case c;
            c.name = name;
            cases.push_back(c);
        }
        else if (line.rfind("p ", 0) == 0 && !cases.empty())
        {
            P p{};
            std::sscanf(line.c_str(), "p %f %f %f %f", &p.r, &p.c, &p.len,
                        &p.phi);
            cases.back().p.push_back(p);
        }
        else if (line.rfind("l ", 0) == 0 && !cases.empty())
        {
            L l{};
            std::sscanf(line.c_str(), "l %f %f %f %f %f %f", &l.br, &l.bc,
                        &l.er, &l.ec, &l.len, &l.phi);
            cases.back().l.push_back(l);
        }
    }

    for (const Case& cs : cases)
    {
        hv::XldCont contour;
        for (const P& p : cs.p)
            contour.push_back(p.c, p.r);
        const hv::XldPolygonInfo poly = hv::getPolygonXld(contour);
        bool ok = poly.row.size() == cs.p.size() &&
                  poly.col.size() == cs.p.size() &&
                  poly.length.size() == cs.p.size() &&
                  poly.phi.size() == cs.p.size();
        if (ok)
            for (size_t i = 0; i < cs.p.size(); ++i)
            {
                if (!close(poly.row[i], cs.p[i].r) ||
                    !close(poly.col[i], cs.p[i].c) ||
                    !close(poly.length[i], cs.p[i].len) ||
                    !close(poly.phi[i], cs.p[i].phi))
                {
                    ok = false;
                    break;
                }
            }
        ++checks;
        std::printf("%s polygon %s\n", ok ? "PASS" : "FAIL",
                    cs.name.c_str());
        if (!ok)
            ++failCount;

        const hv::XldLinesInfo lines = hv::getLinesXld(contour);
        ok = lines.beginRow.size() == cs.l.size() &&
             lines.beginCol.size() == cs.l.size() &&
             lines.endRow.size() == cs.l.size() &&
             lines.endCol.size() == cs.l.size() &&
             lines.length.size() == cs.l.size() &&
             lines.phi.size() == cs.l.size();
        if (ok)
            for (size_t i = 0; i < cs.l.size(); ++i)
            {
                if (!close(lines.beginRow[i], cs.l[i].br) ||
                    !close(lines.beginCol[i], cs.l[i].bc) ||
                    !close(lines.endRow[i], cs.l[i].er) ||
                    !close(lines.endCol[i], cs.l[i].ec) ||
                    !close(lines.length[i], cs.l[i].len) ||
                    !close(lines.phi[i], cs.l[i].phi))
                {
                    ok = false;
                    break;
                }
            }
        ++checks;
        std::printf("%s lines %s\n", ok ? "PASS" : "FAIL",
                    cs.name.c_str());
        if (!ok)
            ++failCount;
    }

    std::printf("get-polygon-xld: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
