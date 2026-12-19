// vision_gui：算子测试界面（Win32，不依赖 MFC / HALCON）。
//
// 功能：
//   打开图片（PNG/BMP/JPG/TIFF）→ 选择算子/参数 → 运行 → 画布叠加显示
//   Region（半透明）与 XLD（绿色）→ 文本输出 → 导出 result.png/txt/csv。
//
// 快捷键：F5 运行、Ctrl+O 打开、Ctrl+S 导出、双击画布适配窗口。
// 命令行：vision_gui [--open <image>] [--selftest]
//
// 说明：界面与 vision_ops 共用 apps/ops 的算子注册表与渲染代码。
#include "ops_registry.h"
#include "ops_render.h"

#include "region_ops.h"
#include "threshold.h"
#include "vision_io.h"

#include <windows.h>
#include <commdlg.h>
#include <shellapi.h>
#include <windowsx.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

// ---------------------------------------------------------------- 常量
const wchar_t* kMainClass = L"VisionGuiMain";
const wchar_t* kCanvasClass = L"VisionGuiCanvas";

enum : int
{
    ID_OPEN = 1001,
    ID_SAVE = 1002,
    ID_RUN = 1003,
    ID_FIT = 1004,
    ID_ONE = 1005,
    ID_RESET = 1006,
    ID_CATEGORY = 1100,
    ID_OPLIST = 1101,
    ID_OUTPUT = 1200,
    ID_STATUS = 1300,
    ID_SHOW_CONTOURS = 1400,
    ID_SHOW_REGIONS = 1401,
    ID_CLEAR_REGION = 1402,
    ID_CANVAS = 1500
};

const UINT WM_APP_RUN_DONE = WM_APP + 1;

const int kToolbarH = 46;
const int kLeftW = 316;
const int kRightW = 348;
const int kStatusH = 26;

struct ParamRow
{
    const vops::ParamSpec* spec = nullptr;
    HWND label = nullptr;
    HWND ctrl = nullptr;
};

struct AppState
{
    HWND main = nullptr;
    HWND canvas = nullptr;
    HWND category = nullptr;
    HWND opList = nullptr;
    HWND paramTitle = nullptr;
    HWND regionInfo = nullptr;
    HWND outEdit = nullptr;
    HWND status = nullptr;
    HWND runBtn = nullptr;
    HWND showContours = nullptr;
    HWND showRegions = nullptr;

    std::vector<int> filteredOps; // allOps 下标的过滤结果
    std::string currentOp;
    std::vector<ParamRow> rows;

    cv::Mat gray;    // 输入（单通道，保持位深）
    hv::Image image; // 输入
    std::wstring imagePath;

    hv::Region currentRegion;
    std::vector<hv::Region> currentRegions;
    bool hasRegion = false;

    vops::OpOutput lastOut;
    cv::Mat baseBgr; // 输入图 BGR（显示用）
    cv::Mat display; // 叠加后的显示图
    HBITMAP dib = nullptr;
    void* dibBits = nullptr;
    int dibW = 0, dibH = 0;

    double zoom = 1.0;
    bool fit = true;
    int panX = 0, panY = 0;
    bool dragging = false;
    POINT dragStart{0, 0};
    int dragPanX = 0, dragPanY = 0;

    bool running = false;
    std::thread worker;
    std::mutex resultMutex;
    vops::OpOutput pendingOut;
    std::map<std::string, std::string> pendingParams;
    std::string pendingOp;

    HFONT uiFont = nullptr;
    HFONT monoFont = nullptr;
};

AppState g;

// ---------------------------------------------------------------- 工具
std::wstring widen(const std::string& s)
{
    if (s.empty())
        return L"";
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(),
                                      nullptr, 0);
    std::wstring w((size_t)n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), &w[0], n);
    return w;
}

std::string narrow(const std::wstring& w)
{
    if (w.empty())
        return "";
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(),
                                      nullptr, 0, nullptr, nullptr);
    std::string s((size_t)n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(), &s[0], n, nullptr,
                        nullptr);
    return s;
}

std::string getWindowText(HWND h)
{
    const int n = GetWindowTextLengthW(h);
    std::wstring w((size_t)n + 1, L'\0');
    GetWindowTextW(h, &w[0], n + 1);
    w.resize((size_t)n);
    return narrow(w);
}

void setWindowText(HWND h, const std::string& s)
{
    SetWindowTextW(h, widen(s).c_str());
}

/// 编辑框需要 CRLF 才能正确换行。
void setEditText(HWND h, const std::string& s)
{
    std::string crlf;
    crlf.reserve(s.size() + s.size() / 8);
    for (char c : s)
    {
        if (c == '\n')
            crlf.push_back('\r');
        crlf.push_back(c);
    }
    SetWindowTextW(h, widen(crlf).c_str());
}

std::string trim(std::string s)
{
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' ||
                          s.front() == '\r' || s.front() == '\n'))
        s.erase(s.begin());
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' ||
                          s.back() == '\r' || s.back() == '\n'))
        s.pop_back();
    return s;
}

/// 读文件字节 → cv::imdecode（支持中文/Unicode 路径）。
bool loadImageUnicode(const std::wstring& path, cv::Mat& gray, std::string& err)
{
    std::ifstream f(path.c_str(), std::ios::binary);
    if (!f)
    {
        err = "无法打开文件";
        return false;
    }
    std::vector<unsigned char> buf((std::istreambuf_iterator<char>(f)),
                                   std::istreambuf_iterator<char>());
    if (buf.empty())
    {
        err = "文件为空";
        return false;
    }
    cv::Mat raw = cv::imdecode(buf, cv::IMREAD_UNCHANGED);
    if (raw.empty())
    {
        err = "不是可解码的图像（PNG/BMP/JPG/TIFF）";
        return false;
    }
    if (raw.channels() > 1)
    {
        cv::Mat g;
        if (raw.channels() == 3)
            cv::cvtColor(raw, g, cv::COLOR_BGR2GRAY);
        else if (raw.channels() == 4)
            cv::cvtColor(raw, g, cv::COLOR_BGRA2GRAY);
        else
            g = raw;
        gray = g;
    }
    else
        gray = raw;
    if (gray.depth() != CV_8U && gray.depth() != CV_16U &&
        gray.depth() != CV_32F && gray.depth() != CV_16S)
    {
        cv::Mat tmp;
        gray.convertTo(tmp, CV_32F);
        gray = tmp;
    }
    return true;
}

bool savePngUnicode(const std::wstring& path, const cv::Mat& img)
{
    std::vector<unsigned char> buf;
    if (!cv::imencode(".png", img, buf))
        return false;
    std::ofstream f(path.c_str(), std::ios::binary);
    if (!f)
        return false;
    f.write((const char*)buf.data(), (std::streamsize)buf.size());
    return (bool)f;
}

void writeTextUnicode(const std::wstring& path, const std::string& text)
{
    std::ofstream f(path.c_str(), std::ios::binary);
    if (!f)
        return;
    f.write(text.data(), (std::streamsize)text.size());
}

// ---------------------------------------------------------------- 画布
double currentScale(HWND canvas)
{
    if (g.display.empty())
        return 1.0;
    if (!g.fit)
        return g.zoom;
    RECT rc;
    GetClientRect(canvas, &rc);
    const double sw = (double)(rc.right - rc.left - 20) / g.display.cols;
    const double sh = (double)(rc.bottom - rc.top - 20) / g.display.rows;
    return std::max(0.01, std::min(sw, sh));
}

void currentOffset(HWND canvas, double scale, int& ox, int& oy)
{
    RECT rc;
    GetClientRect(canvas, &rc);
    const int cw = rc.right - rc.left;
    const int ch = rc.bottom - rc.top;
    if (g.fit || g.display.empty())
    {
        ox = (int)std::lround((cw - g.display.cols * scale) / 2.0);
        oy = (int)std::lround((ch - g.display.rows * scale) / 2.0);
    }
    else
    {
        ox = g.panX;
        oy = g.panY;
    }
}

/// display 变化后重建 DIB。
void rebuildDib()
{
    if (g.dib)
    {
        DeleteObject(g.dib);
        g.dib = nullptr;
        g.dibBits = nullptr;
    }
    g.dibW = g.dibH = 0;
    if (g.display.empty())
        return;
    BITMAPINFO bi;
    std::memset(&bi, 0, sizeof(bi));
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bi.bmiHeader.biWidth = g.display.cols;
    bi.bmiHeader.biHeight = -g.display.rows;
    bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 32;
    bi.bmiHeader.biCompression = BI_RGB;
    g.dib = CreateDIBSection(nullptr, &bi, DIB_RGB_COLORS, &g.dibBits, nullptr,
                             0);
    if (!g.dib)
        return;
    cv::Mat bgra(g.display.rows, g.display.cols, CV_8UC4, g.dibBits);
    cv::cvtColor(g.display, bgra, cv::COLOR_BGR2BGRA);
    g.dibW = g.display.cols;
    g.dibH = g.display.rows;
}

void rebuildDisplay()
{
    if (g.baseBgr.empty())
    {
        g.display.release();
        rebuildDib();
        if (g.canvas)
            InvalidateRect(g.canvas, nullptr, FALSE);
        return;
    }
    const bool showRegions =
        g.showRegions && SendMessageW(g.showRegions, BM_GETCHECK, 0, 0) ==
                             BST_CHECKED;
    const bool showContours =
        g.showContours && SendMessageW(g.showContours, BM_GETCHECK, 0, 0) ==
                              BST_CHECKED;
    g.display = vops::drawOverlay(
        g.baseBgr, showRegions ? g.lastOut.regions : std::vector<hv::Region>(),
        showContours ? g.lastOut.contours : std::vector<hv::XldCont>());
    rebuildDib();
    if (g.canvas)
        InvalidateRect(g.canvas, nullptr, FALSE);
}

void paintCanvas(HWND hwnd)
{
    PAINTSTRUCT ps;
    HDC hdc = BeginPaint(hwnd, &ps);
    RECT rc;
    GetClientRect(hwnd, &rc);
    const int cw = rc.right - rc.left;
    const int ch = rc.bottom - rc.top;

    HDC mem = CreateCompatibleDC(hdc);
    HBITMAP back =
        CreateCompatibleBitmap(hdc, std::max(1, cw), std::max(1, ch));
    HGDIOBJ oldBmp = SelectObject(mem, back);
    HBRUSH bg = CreateSolidBrush(RGB(40, 42, 46));
    FillRect(mem, &rc, bg);
    DeleteObject(bg);

    if (!g.display.empty() && g.dib)
    {
        const double scale = currentScale(hwnd);
        int ox = 0, oy = 0;
        currentOffset(hwnd, scale, ox, oy);
        const int dw = std::max(1, (int)std::lround(g.display.cols * scale));
        const int dh = std::max(1, (int)std::lround(g.display.rows * scale));
        SetStretchBltMode(mem, COLORONCOLOR);
        BITMAPINFO bi;
        std::memset(&bi, 0, sizeof(bi));
        bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        bi.bmiHeader.biWidth = g.dibW;
        bi.bmiHeader.biHeight = -g.dibH;
        bi.bmiHeader.biPlanes = 1;
        bi.bmiHeader.biBitCount = 32;
        bi.bmiHeader.biCompression = BI_RGB;
        StretchDIBits(mem, ox, oy, dw, dh, 0, 0, g.dibW, g.dibH, g.dibBits,
                      &bi, DIB_RGB_COLORS, SRCCOPY);
        HPEN pen = CreatePen(PS_SOLID, 1, RGB(90, 94, 100));
        HGDIOBJ oldPen = SelectObject(mem, pen);
        HGDIOBJ oldBrush = SelectObject(mem, GetStockObject(NULL_BRUSH));
        Rectangle(mem, ox - 1, oy - 1, ox + dw + 1, oy + dh + 1);
        SelectObject(mem, oldBrush);
        SelectObject(mem, oldPen);
        DeleteObject(pen);
    }
    else
    {
        SetBkMode(mem, TRANSPARENT);
        SetTextColor(mem, RGB(200, 204, 210));
        RECT tr = rc;
        DrawTextW(mem, L"打开一张图片开始（Ctrl+O，或拖拽文件到窗口）", -1, &tr,
                  DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    }

    BitBlt(hdc, 0, 0, cw, ch, mem, 0, 0, SRCCOPY);
    SelectObject(mem, oldBmp);
    DeleteObject(back);
    DeleteDC(mem);
    EndPaint(hwnd, &ps);
}

void loadImage(const std::wstring& path)
{
    cv::Mat gray;
    std::string err;
    if (!loadImageUnicode(path, gray, err))
    {
        MessageBoxW(g.main, widen("打开失败：" + err).c_str(), L"vision_gui",
                    MB_ICONERROR | MB_OK);
        return;
    }
    g.gray = gray;
    g.image = hv::Image::fromMat(gray);
    g.imagePath = path;
    g.baseBgr = vops::toBgr(gray);
    g.lastOut = vops::OpOutput();
    g.currentRegion = hv::Region();
    g.currentRegions.clear();
    g.hasRegion = false;
    g.fit = true;
    rebuildDisplay();
    const size_t slash = path.find_last_of(L"\\/");
    const std::wstring name =
        slash == std::wstring::npos ? path : path.substr(slash + 1);
    std::ostringstream os;
    os << "已打开: " << narrow(name) << "  (" << gray.cols << " x "
       << gray.rows << ", depth=" << gray.depth() << ")";
    setWindowText(g.status, os.str());
    if (g.regionInfo)
        setWindowText(g.regionInfo, "当前区域: 无（用 threshold/connection 生成）");
}

// ---------------------------------------------------------------- 参数控件
const vops::OpSpec* currentSpec()
{
    if (g.currentOp.empty())
        return nullptr;
    return vops::findOp(g.currentOp);
}

void layoutParamRows()
{
    if (!currentSpec())
        return;
    int y = 346;
    for (ParamRow& r : g.rows)
    {
        MoveWindow(r.label, 14, y + 3, 116, 20, TRUE);
        MoveWindow(r.ctrl, 134, y, 164, 22, TRUE);
        y += 27;
    }
}

void clearParamRows()
{
    for (ParamRow& r : g.rows)
    {
        if (r.label)
            DestroyWindow(r.label);
        if (r.ctrl)
            DestroyWindow(r.ctrl);
    }
    g.rows.clear();
}

void buildParamRows()
{
    clearParamRows();
    const vops::OpSpec* spec = currentSpec();
    if (!spec)
        return;
    for (const vops::ParamSpec& p : spec->params)
    {
        ParamRow row;
        row.spec = &p;
        row.label = CreateWindowExW(0, L"STATIC", widen(p.label).c_str(),
                                    WS_CHILD | WS_VISIBLE | SS_LEFT, 0, 0, 100,
                                    20, g.main, nullptr, nullptr, nullptr);
        if (p.kind == "enum")
        {
            row.ctrl = CreateWindowExW(
                WS_EX_CLIENTEDGE, L"ComboBox", L"",
                WS_CHILD | WS_VISIBLE | WS_TABSTOP | CBS_DROPDOWNLIST |
                    WS_VSCROLL,
                0, 0, 100, 200, g.main, nullptr, nullptr, nullptr);
            std::string choices = p.choices;
            size_t start = 0;
            while (start <= choices.size())
            {
                const size_t comma = choices.find(',', start);
                std::string item = choices.substr(
                    start, comma == std::string::npos ? std::string::npos
                                                      : comma - start);
                item = trim(item);
                if (!item.empty())
                {
                    SendMessageW(row.ctrl, CB_ADDSTRING, 0,
                                 (LPARAM)widen(item).c_str());
                    if (item == p.def)
                    {
                        const int count = (int)SendMessageW(
                            row.ctrl, CB_GETCOUNT, 0, 0);
                        SendMessageW(row.ctrl, CB_SETCURSEL,
                                     (WPARAM)(count - 1), 0);
                    }
                }
                if (comma == std::string::npos)
                    break;
                start = comma + 1;
            }
            if (SendMessageW(row.ctrl, CB_GETCURSEL, 0, 0) == CB_ERR &&
                SendMessageW(row.ctrl, CB_GETCOUNT, 0, 0) > 0)
                SendMessageW(row.ctrl, CB_SETCURSEL, 0, 0);
        }
        else if (p.kind == "bool")
        {
            row.ctrl = CreateWindowExW(
                0, L"BUTTON", L"",
                WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_AUTOCHECKBOX, 0, 0, 100,
                24, g.main, nullptr, nullptr, nullptr);
            SendMessageW(row.ctrl, BM_SETCHECK,
                         p.def == "true" ? BST_CHECKED : BST_UNCHECKED, 0);
        }
        else
        {
            row.ctrl = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT",
                                       widen(p.def).c_str(),
                                       WS_CHILD | WS_VISIBLE | WS_TABSTOP |
                                           ES_AUTOHSCROLL,
                                       0, 0, 100, 24, g.main, nullptr, nullptr,
                                       nullptr);
        }
        SendMessageW(row.label, WM_SETFONT, (WPARAM)g.uiFont, TRUE);
        SendMessageW(row.ctrl, WM_SETFONT, (WPARAM)g.uiFont, TRUE);
        g.rows.push_back(row);
    }
    layoutParamRows();
}

std::map<std::string, std::string> collectParams()
{
    std::map<std::string, std::string> params;
    for (const ParamRow& r : g.rows)
    {
        if (!r.spec || !r.ctrl)
            continue;
        std::string v;
        if (r.spec->kind == "bool")
            v = SendMessageW(r.ctrl, BM_GETCHECK, 0, 0) == BST_CHECKED ? "true"
                                                                      : "false";
        else if (r.spec->kind == "enum")
        {
            const int sel = (int)SendMessageW(r.ctrl, CB_GETCURSEL, 0, 0);
            wchar_t buf[256] = {0};
            if (sel >= 0)
                SendMessageW(r.ctrl, CB_GETLBTEXT, (WPARAM)sel, (LPARAM)buf);
            v = narrow(buf);
        }
        else
            v = getWindowText(r.ctrl);
        params[r.spec->name] = trim(v);
    }
    return params;
}

void fillOpList()
{
    const int cat = (int)SendMessageW(g.category, CB_GETCURSEL, 0, 0);
    const std::string catName =
        cat >= 0 && cat < (int)vops::categories().size()
            ? vops::categories()[(size_t)cat]
            : "";
    g.filteredOps.clear();
    SendMessageW(g.opList, LB_RESETCONTENT, 0, 0);
    const auto& ops = vops::allOps();
    for (size_t i = 0; i < ops.size(); ++i)
    {
        if (ops[i].category != catName)
            continue;
        g.filteredOps.push_back((int)i);
        SendMessageW(g.opList, LB_ADDSTRING, 0,
                     (LPARAM)widen(ops[i].title).c_str());
    }
    if (!g.filteredOps.empty())
    {
        SendMessageW(g.opList, LB_SETCURSEL, 0, 0);
        g.currentOp = ops[(size_t)g.filteredOps[0]].id;
        buildParamRows();
    }
    else
    {
        g.currentOp.clear();
        clearParamRows();
    }
}

void onOpChanged()
{
    const int sel = (int)SendMessageW(g.opList, LB_GETCURSEL, 0, 0);
    if (sel < 0 || sel >= (int)g.filteredOps.size())
        return;
    g.currentOp = vops::allOps()[(size_t)g.filteredOps[(size_t)sel]].id;
    buildParamRows();
    std::ostringstream os;
    const vops::OpSpec* spec = currentSpec();
    os << "算子: " << (spec ? spec->title : "") << "  (" << g.currentOp << ")";
    setWindowText(g.status, os.str());
}

/// 按 id 选中算子（供 --op 命令行与测试使用）。
bool selectOpById(const std::string& id)
{
    const vops::OpSpec* spec = vops::findOp(id);
    if (!spec)
        return false;
    const auto& cats = vops::categories();
    int cat = -1;
    for (size_t i = 0; i < cats.size(); ++i)
        if (cats[i] == spec->category)
            cat = (int)i;
    if (cat < 0)
        return false;
    SendMessageW(g.category, CB_SETCURSEL, (WPARAM)cat, 0);
    fillOpList();
    for (size_t i = 0; i < g.filteredOps.size(); ++i)
    {
        if (vops::allOps()[(size_t)g.filteredOps[i]].id == id)
        {
            SendMessageW(g.opList, LB_SETCURSEL, (WPARAM)i, 0);
            onOpChanged();
            return true;
        }
    }
    return false;
}

// ---------------------------------------------------------------- 运行
void updateRegionInfo()
{
    if (!g.regionInfo)
        return;
    std::ostringstream os;
    if (g.hasRegion)
    {
        const hv::BBox b = g.currentRegion.bbox();
        os << "当前区域: 面积 " << g.currentRegion.area() << "，bbox (" << b.row1
           << "," << b.col1 << ")-(" << b.row2 << "," << b.col2 << ")";
    }
    else
        os << "当前区域: 无（区域类算子用整幅图）";
    setWindowText(g.regionInfo, os.str());
}

void startRun()
{
    if (g.running)
        return;
    const vops::OpSpec* spec = currentSpec();
    if (!spec)
        return;
    if (g.image.empty())
    {
        MessageBoxW(g.main, L"请先打开一张图片（Ctrl+O）。", L"vision_gui",
                    MB_ICONINFORMATION | MB_OK);
        return;
    }
    if ((spec->input == vops::InputKind::Region ||
         spec->input == vops::InputKind::Regions) &&
        !g.hasRegion)
    {
        // 界面要能单独测任何一个算子：区域输入类算子在没有“当前区域”时
        // 自动用 threshold(0..128) 播一个，避免必须先手动跑一遍区域算子。
        g.currentRegion = hv::threshold(g.image, 0, 128);
        g.currentRegions = {g.currentRegion};
        g.hasRegion = !g.currentRegion.empty();
        if (!g.hasRegion)
        {
            MessageBoxW(g.main,
                        L"该算子需要“当前区域”，且自动播种的 threshold(0,128) "
                        L"为空：请先运行 threshold / connection 等区域算子。",
                        L"vision_gui", MB_ICONINFORMATION | MB_OK);
            return;
        }
        setWindowText(g.status, "已自动播种区域（threshold 0..128）");
    }

    const std::string op = spec->id;
    const std::map<std::string, std::string> params = collectParams();
    const hv::Image image = g.image;
    const hv::Region region = g.currentRegion;
    const bool hasRegion = g.hasRegion;
    const std::vector<hv::XldCont> contours = g.lastOut.contours;
    const std::vector<hv::Region> regions = g.currentRegions;

    g.running = true;
    EnableWindow(g.runBtn, FALSE);
    setWindowText(g.status, "运行中...");
    if (g.worker.joinable())
        g.worker.join();
    g.worker = std::thread([op, params, image, region, hasRegion, contours,
                            regions] {
        vops::OpOutput out =
            vops::runOp(op, image, region, hasRegion, params, contours,
                        regions);
        {
            std::lock_guard<std::mutex> lock(g.resultMutex);
            g.pendingOut = std::move(out);
            g.pendingParams = params;
            g.pendingOp = op;
        }
        PostMessageW(g.main, WM_APP_RUN_DONE, 0, 0);
    });
}

void onRunDone()
{
    if (g.worker.joinable())
        g.worker.join();
    g.running = false;
    EnableWindow(g.runBtn, TRUE);

    vops::OpOutput out;
    std::map<std::string, std::string> params;
    std::string op;
    {
        std::lock_guard<std::mutex> lock(g.resultMutex);
        out = std::move(g.pendingOut);
        params = g.pendingParams;
        op = g.pendingOp;
    }
    g.lastOut = out;

    if (out.ok)
    {
        const bool regionOp = op == "threshold" || op == "connection" ||
                              op == "select_shape" || op == "shape_trans" ||
                              op == "fill_up";
        if (!out.regions.empty())
        {
            g.currentRegion = hv::union1(out.regions);
            g.currentRegions = out.regions;
            g.hasRegion = !g.currentRegion.empty();
        }
        else if (regionOp)
        {
            g.currentRegion = hv::Region();
            g.currentRegions.clear();
            g.hasRegion = false;
        }
        updateRegionInfo();
    }

    rebuildDisplay();

    std::string text =
        vops::resultText(op, params, out, g.gray.cols, g.gray.rows);
    if (!out.ok)
        text = std::string("运行失败：") + out.error + "\n";
    setEditText(g.outEdit, text);

    std::ostringstream os;
    if (out.ok)
    {
        os << "完成: " << out.ms << " ms";
        if (out.regionCount)
            os << " | 区域 " << out.regionCount;
        if (out.contourCount)
            os << " | 链 " << out.contourCount << " / 点 " << out.pointCount;
    }
    else
        os << "失败: " << out.error;
    setWindowText(g.status, os.str());
    if (g.canvas)
        InvalidateRect(g.canvas, nullptr, FALSE);
}

// ---------------------------------------------------------------- 导出
std::wstring baseName(const std::wstring& path)
{
    const size_t dot = path.find_last_of(L'.');
    const size_t slash = path.find_last_of(L"\\/");
    if (dot == std::wstring::npos ||
        (slash != std::wstring::npos && dot < slash))
        return path;
    return path.substr(0, dot);
}

void saveResult()
{
    if (g.display.empty())
    {
        MessageBoxW(g.main, L"没有可导出的结果，请先运行算子。", L"vision_gui",
                    MB_ICONINFORMATION | MB_OK);
        return;
    }
    wchar_t file[MAX_PATH] = L"result.png";
    OPENFILENAMEW ofn;
    std::memset(&ofn, 0, sizeof(ofn));
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = g.main;
    ofn.lpstrFilter = L"PNG 图像\0*.png\0所有文件\0*.*\0";
    ofn.lpstrFile = file;
    ofn.nMaxFile = MAX_PATH;
    ofn.lpstrDefExt = L"png";
    ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST;
    if (!GetSaveFileNameW(&ofn))
        return;
    const std::wstring base = baseName(file);
    if (!savePngUnicode(base + L".png", g.display))
    {
        MessageBoxW(g.main, L"写出 PNG 失败。", L"vision_gui",
                    MB_ICONERROR | MB_OK);
        return;
    }
    const std::string text = getWindowText(g.outEdit);
    writeTextUnicode(base + L".txt", text + "\n");
    if (!g.lastOut.contours.empty())
        writeTextUnicode(base + L".csv",
                         vops::contoursCsv(g.lastOut.contours));
    std::wstring msg =
        L"已导出：\n" + base + L".png\n" + base + L".txt";
    if (!g.lastOut.contours.empty())
        msg += L"\n" + base + L".csv";
    MessageBoxW(g.main, msg.c_str(), L"vision_gui", MB_ICONINFORMATION | MB_OK);
}

void openImageDialog()
{
    if (g.running)
        return;
    wchar_t file[MAX_PATH] = L"";
    OPENFILENAMEW ofn;
    std::memset(&ofn, 0, sizeof(ofn));
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = g.main;
    ofn.lpstrFilter =
        L"图像\0*.png;*.bmp;*.jpg;*.jpeg;*.tif;*.tiff\0所有文件\0*.*\0";
    ofn.lpstrFile = file;
    ofn.nMaxFile = MAX_PATH;
    ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST;
    if (!GetOpenFileNameW(&ofn))
        return;
    loadImage(file);
}

// ---------------------------------------------------------------- 布局
void layout()
{
    RECT rc;
    GetClientRect(g.main, &rc);
    const int W = rc.right - rc.left;
    const int H = rc.bottom - rc.top;
    const int bottom = H - kStatusH;

    MoveWindow(g.canvas, kLeftW, kToolbarH,
               std::max(100, W - kLeftW - kRightW),
               std::max(100, bottom - kToolbarH), TRUE);
    MoveWindow(g.outEdit, W - kRightW + 6, kToolbarH + 12, kRightW - 18,
               std::max(80, bottom - kToolbarH - 24), TRUE);
    MoveWindow(g.status, 4, H - kStatusH + 4, std::max(100, W - 8), 20, TRUE);

    MoveWindow(g.category, 12, 54, 286, 200, TRUE);
    MoveWindow(g.opList, 12, 84, 286, 190, TRUE);
    MoveWindow(g.regionInfo, 12, 280, 286, 40, TRUE);
    if (g.paramTitle)
        MoveWindow(g.paramTitle, 12, 322, 286, 20, TRUE);

    if (g.showRegions)
        MoveWindow(g.showRegions, 12, bottom - 72, 140, 22, TRUE);
    if (g.showContours)
        MoveWindow(g.showContours, 158, bottom - 72, 140, 22, TRUE);
    if (g.runBtn)
        MoveWindow(g.runBtn, 12, bottom - 44, 286, 34, TRUE);

    // 顶部工具栏
    int x = 12;
    const struct
    {
        int id, w;
    } kTop[] = {{ID_OPEN, 116}, {ID_SAVE, 116}, {ID_RUN, 92},
                {ID_FIT, 92},   {ID_ONE, 58},   {ID_CLEAR_REGION, 96}};
    for (const auto& b : kTop)
    {
        HWND h = GetDlgItem(g.main, b.id);
        if (h)
            MoveWindow(h, x, 8, b.w, 30, TRUE);
        x += b.w + 8;
    }
}

void createFonts()
{
    g.uiFont = CreateFontW(-15, 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET,
                           OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                           CLEARTYPE_QUALITY, DEFAULT_PITCH,
                           L"Microsoft YaHei UI");
    g.monoFont = CreateFontW(-14, 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET,
                             OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                             CLEARTYPE_QUALITY, FIXED_PITCH, L"Consolas");
}

void createControls(HWND hwnd)
{
    auto btn = [&](const wchar_t* text, int id) {
        return CreateWindowExW(
            0, L"BUTTON", text,
            WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON, 0, 0, 100, 30,
            hwnd, (HMENU)(INT_PTR)id, nullptr, nullptr);
    };
    btn(L"打开图片 (Ctrl+O)", ID_OPEN);
    btn(L"导出结果 (Ctrl+S)", ID_SAVE);
    g.runBtn = btn(L"运行 (F5)", ID_RUN);
    btn(L"适配窗口", ID_FIT);
    btn(L"1:1", ID_ONE);
    btn(L"清空区域", ID_CLEAR_REGION);

    g.category = CreateWindowExW(
        0, L"ComboBox", L"",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | CBS_DROPDOWNLIST | WS_VSCROLL, 0,
        0, 200, 200, hwnd, (HMENU)(INT_PTR)ID_CATEGORY, nullptr, nullptr);
    for (const std::string& c : vops::categories())
        SendMessageW(g.category, CB_ADDSTRING, 0, (LPARAM)widen(c).c_str());
    SendMessageW(g.category, CB_SETCURSEL, 0, 0);

    g.opList = CreateWindowExW(
        WS_EX_CLIENTEDGE, L"LISTBOX", L"",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | WS_VSCROLL | LBS_NOTIFY, 0, 0, 200,
        200, hwnd, (HMENU)(INT_PTR)ID_OPLIST, nullptr, nullptr);

    g.regionInfo = CreateWindowExW(0, L"STATIC", L"当前区域: 无",
                                   WS_CHILD | WS_VISIBLE | SS_LEFT, 0, 0, 200,
                                   40, hwnd, nullptr, nullptr, nullptr);

    g.paramTitle = CreateWindowExW(0, L"STATIC", L"参数",
                                   WS_CHILD | WS_VISIBLE | SS_LEFT, 0, 0, 200,
                                   20, hwnd, nullptr, nullptr, nullptr);

    g.showRegions = CreateWindowExW(
        0, L"BUTTON", L"显示区域",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_AUTOCHECKBOX, 0, 0, 130, 22,
        hwnd, (HMENU)(INT_PTR)ID_SHOW_REGIONS, nullptr, nullptr);
    SendMessageW(g.showRegions, BM_SETCHECK, BST_CHECKED, 0);
    g.showContours = CreateWindowExW(
        0, L"BUTTON", L"显示轮廓",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_AUTOCHECKBOX, 0, 0, 130, 22,
        hwnd, (HMENU)(INT_PTR)ID_SHOW_CONTOURS, nullptr, nullptr);
    SendMessageW(g.showContours, BM_SETCHECK, BST_CHECKED, 0);

    g.outEdit = CreateWindowExW(
        WS_EX_CLIENTEDGE, L"EDIT", L"",
        WS_CHILD | WS_VISIBLE | WS_VSCROLL | WS_HSCROLL | ES_MULTILINE |
            ES_READONLY | ES_AUTOVSCROLL,
        0, 0, 200, 200, hwnd, (HMENU)(INT_PTR)ID_OUTPUT, nullptr, nullptr);

    g.status = CreateWindowExW(0, L"STATIC", L"就绪", WS_CHILD | WS_VISIBLE,
                               0, 0, 200, 20, hwnd, (HMENU)(INT_PTR)ID_STATUS,
                               nullptr, nullptr);

    WNDCLASSEXW cc;
    std::memset(&cc, 0, sizeof(cc));
    cc.cbSize = sizeof(cc);
    cc.style = CS_HREDRAW | CS_VREDRAW;
    cc.lpfnWndProc = [](HWND h, UINT m, WPARAM w, LPARAM l) -> LRESULT {
        switch (m)
        {
        case WM_PAINT:
            paintCanvas(h);
            return 0;
        case WM_ERASEBKGND:
            return 1;
        case WM_MOUSEWHEEL: {
            const short delta = GET_WHEEL_DELTA_WPARAM(w);
            POINT pt;
            pt.x = GET_X_LPARAM(l);
            pt.y = GET_Y_LPARAM(l);
            ScreenToClient(h, &pt);
            const double s = currentScale(h);
            int cx = 0, cy = 0;
            currentOffset(h, s, cx, cy);
            const double ix = (pt.x - cx) / s;
            const double iy = (pt.y - cy) / s;
            double z = s * (delta > 0 ? 1.15 : 1.0 / 1.15);
            z = std::max(0.02, std::min(40.0, z));
            g.zoom = z;
            g.fit = false;
            g.panX = (int)std::lround(pt.x - ix * z);
            g.panY = (int)std::lround(pt.y - iy * z);
            InvalidateRect(h, nullptr, FALSE);
            return 0;
        }
        case WM_LBUTTONDOWN: {
            SetCapture(h);
            g.dragging = true;
            g.dragStart.x = GET_X_LPARAM(l);
            g.dragStart.y = GET_Y_LPARAM(l);
            const double s = currentScale(h);
            int cx = 0, cy = 0;
            currentOffset(h, s, cx, cy);
            g.dragPanX = cx;
            g.dragPanY = cy;
            g.fit = false;
            g.zoom = s;
            SetCursor(LoadCursor(nullptr, IDC_SIZEALL));
            return 0;
        }
        case WM_MOUSEMOVE:
            if (g.dragging)
            {
                g.panX = g.dragPanX + (GET_X_LPARAM(l) - g.dragStart.x);
                g.panY = g.dragPanY + (GET_Y_LPARAM(l) - g.dragStart.y);
                InvalidateRect(h, nullptr, FALSE);
            }
            return 0;
        case WM_LBUTTONUP:
            if (g.dragging)
            {
                g.dragging = false;
                ReleaseCapture();
            }
            return 0;
        case WM_LBUTTONDBLCLK:
            g.fit = true;
            InvalidateRect(h, nullptr, FALSE);
            return 0;
        }
        return DefWindowProcW(h, m, w, l);
    };
    cc.hInstance = GetModuleHandleW(nullptr);
    cc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    cc.hbrBackground = nullptr;
    cc.lpszClassName = kCanvasClass;
    RegisterClassExW(&cc);

    g.canvas = CreateWindowExW(WS_EX_CLIENTEDGE, kCanvasClass, L"",
                               WS_CHILD | WS_VISIBLE, 0, 0, 200, 200, hwnd,
                               (HMENU)(INT_PTR)ID_CANVAS, nullptr, nullptr);

    HWND controls[] = {g.category, g.opList,  g.regionInfo, g.paramTitle,
                       g.outEdit,  g.status,  g.showRegions, g.showContours};
    for (HWND c : controls)
        SendMessageW(c, WM_SETFONT, (WPARAM)g.uiFont, TRUE);
    SendMessageW(g.outEdit, WM_SETFONT, (WPARAM)g.monoFont, TRUE);
    for (int id : {ID_OPEN, ID_SAVE, ID_RUN, ID_FIT, ID_ONE, ID_CLEAR_REGION})
        SendMessageW(GetDlgItem(hwnd, id), WM_SETFONT, (WPARAM)g.uiFont, TRUE);
}

// ---------------------------------------------------------------- 窗口过程
LRESULT CALLBACK mainProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    switch (msg)
    {
    case WM_CREATE:
        g.main = hwnd;
        createFonts();
        createControls(hwnd);
        fillOpList();
        layout();
        return 0;

    case WM_SIZE:
        layout();
        return 0;

    case WM_GETMINMAXINFO: {
        MINMAXINFO* mmi = (MINMAXINFO*)lParam;
        mmi->ptMinTrackSize.x = 960;
        mmi->ptMinTrackSize.y = 640;
        return 0;
    }

    case WM_COMMAND: {
        const int id = LOWORD(wParam);
        switch (id)
        {
        case ID_OPEN:
            openImageDialog();
            return 0;
        case ID_SAVE:
            saveResult();
            return 0;
        case ID_RUN:
            startRun();
            return 0;
        case ID_FIT:
            g.fit = true;
            InvalidateRect(g.canvas, nullptr, FALSE);
            return 0;
        case ID_ONE:
            g.fit = false;
            g.zoom = 1.0;
            g.panX = 10;
            g.panY = 10;
            InvalidateRect(g.canvas, nullptr, FALSE);
            return 0;
        case ID_SHOW_REGIONS:
        case ID_SHOW_CONTOURS:
            rebuildDisplay();
            return 0;
        case ID_CLEAR_REGION:
            g.currentRegion = hv::Region();
            g.currentRegions.clear();
            g.hasRegion = false;
            updateRegionInfo();
            setWindowText(g.status, "已清空当前区域（区域类算子将用整幅图）");
            return 0;
        case ID_CATEGORY:
            if (HIWORD(wParam) == CBN_SELCHANGE)
                fillOpList();
            return 0;
        case ID_OPLIST:
            if (HIWORD(wParam) == LBN_SELCHANGE)
                onOpChanged();
            return 0;
        }
        return 0;
    }

    case WM_APP_RUN_DONE:
        onRunDone();
        return 0;

    case WM_DROPFILES: {
        HDROP drop = (HDROP)wParam;
        wchar_t path[MAX_PATH];
        if (DragQueryFileW(drop, 0, path, MAX_PATH))
        {
            DragFinish(drop);
            if (!g.running)
                loadImage(path);
            return 0;
        }
        DragFinish(drop);
        return 0;
    }

    case WM_CLOSE:
        if (g.running)
        {
            if (MessageBoxW(hwnd, L"算子仍在运行，确定退出？", L"vision_gui",
                            MB_ICONQUESTION | MB_YESNO) != IDYES)
                return 0;
            if (g.worker.joinable())
                g.worker.join();
            g.running = false;
        }
        DestroyWindow(hwnd);
        return 0;

    case WM_DESTROY:
        if (g.dib)
            DeleteObject(g.dib);
        if (g.uiFont)
            DeleteObject(g.uiFont);
        if (g.monoFont)
            DeleteObject(g.monoFont);
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wParam, lParam);
}

// ---------------------------------------------------------------- 自检
int runSelftest(const std::wstring& outDir)
{
    int fails = 0;
    cv::Mat gray(96, 96, CV_8U);
    for (int r = 0; r < 96; ++r)
        for (int c = 0; c < 96; ++c)
        {
            const double dx = c - 47.5, dy = r - 47.5;
            double v = (dx * dx + dy * dy < 24 * 24) ? 200.0 : 30.0;
            v += ((r * 37 + c * 53) & 7) * 0.5;
            gray.at<uchar>(r, c) = (uchar)std::min(255.0, std::max(0.0, v));
        }
    hv::Image image = hv::Image::fromMat(gray);
    const std::string ops[] = {"gauss_filter", "smooth_image", "sobel_amp",
                               "edges_sub_pix", "threshold", "connection",
                               "intensity", "region_features", "union1",
                               "sort_region"};
    for (const std::string& id : ops)
    {
        const vops::OpSpec* spec = vops::findOp(id);
        if (!spec)
        {
            ++fails;
            continue;
        }
        hv::Region region;
        bool hasRegion = false;
        if (spec->input == vops::InputKind::Region ||
            spec->input == vops::InputKind::ImageAndRegion)
        {
            region = hv::threshold(image, 0, 128);
            hasRegion = true;
        }
        std::vector<hv::Region> testRegions;
        if (spec->input == vops::InputKind::Regions)
        {
            testRegions.push_back(hv::Region::rectangle(10, 10, 30, 30));
            testRegions.push_back(hv::Region::rectangle(20, 20, 50, 50));
        }
        std::vector<hv::XldCont> contours;
        if (spec->input == vops::InputKind::Contour)
        {
            hv::XldCont c;
            for (int k = 0; k <= 120; ++k)
            {
                const double t = 2.0 * 3.141592653589793 * k / 120.0;
                c.push_back((float)(47.5 + 24.0 * std::cos(t)),
                            (float)(47.5 + 24.0 * std::sin(t)));
            }
            contours.push_back(std::move(c));
        }
        auto params = vops::defaultParams(*spec);
        if (spec->id == "crop_rectangle1")
        {
            params["row2"] = std::to_string(image.height() - 1);
            params["col2"] = std::to_string(image.width() - 1);
        }
        const vops::OpOutput out = vops::runOp(
            id, image, region, hasRegion, params, contours, testRegions);
        std::printf("%s %-16s %.3f ms regions=%zu contours=%zu\n",
                    out.ok ? "PASS" : "FAIL", id.c_str(), out.ms,
                    out.regionCount, out.contourCount);
        if (!out.ok)
            ++fails;
    }
    const hv::Region th = hv::threshold(image, 0, 128);
    const cv::Mat base = vops::toBgr(gray);
    const cv::Mat comp = vops::drawOverlay(base, {th}, {});
    if (comp.empty() || comp.type() != CV_8UC3)
        ++fails;
    else
    {
        std::wstring png = outDir + L"/vision_gui_selftest.png";
        if (!savePngUnicode(png, comp))
        {
            // 某些受限环境下 %TEMP% 的宽字符写被拦截，退回到当前目录。
            png = L"vision_gui_selftest.png";
            if (!savePngUnicode(png, comp))
                ++fails;
        }
        std::printf("render %s: %s\n", comp.cols > 0 ? "PASS" : "FAIL",
                    narrow(png).c_str());
    }
    std::printf("%s: %d failure(s)\n",
                fails ? "SELFTEST FAILED" : "SELFTEST OK", fails);
    return fails ? 1 : 0;
}

} // namespace

int WINAPI wWinMain(HINSTANCE hInst, HINSTANCE, LPWSTR, int)
{
    SetProcessDPIAware();
    int argc = 0;
    LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    std::wstring openPath;
    std::string selectOp;
    bool selftest = false;
    bool runAtStart = false;
    for (int i = 1; i < argc; ++i)
    {
        const std::wstring a = argv[i];
        if (a == L"--selftest")
            selftest = true;
        else if (a == L"--open" && i + 1 < argc)
            openPath = argv[++i];
        else if (a == L"--op" && i + 1 < argc)
            selectOp = narrow(argv[++i]);
        else if (a == L"--run")
            runAtStart = true;
    }
    if (argv)
        LocalFree(argv);

    if (selftest)
    {
        wchar_t tmp[MAX_PATH] = L".";
        GetTempPathW(MAX_PATH, tmp);
        std::wstring dir = tmp;
        while (!dir.empty() && (dir.back() == L'\\' || dir.back() == L'/'))
            dir.pop_back();
        return runSelftest(dir);
    }

    WNDCLASSEXW wc;
    std::memset(&wc, 0, sizeof(wc));
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = mainProc;
    wc.hInstance = hInst;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hIcon = LoadIcon(nullptr, IDI_APPLICATION);
    wc.hbrBackground = (HBRUSH)(COLOR_WINDOW + 1);
    wc.lpszClassName = kMainClass;
    if (!RegisterClassExW(&wc))
        return 1;

    RECT work{0, 0, 1320, 880};
    SystemParametersInfoW(SPI_GETWORKAREA, 0, &work, 0);
    const int winW =
        std::min<int>(1320, std::max<int>(960, work.right - work.left - 40));
    const int winH =
        std::min<int>(880, std::max<int>(640, work.bottom - work.top - 40));
    const int winX = work.left + (work.right - work.left - winW) / 2;
    const int winY = work.top + (work.bottom - work.top - winH) / 2;

    g.main = CreateWindowExW(0, kMainClass,
                             L"Vision 算子测试台 — HALCON 复刻实现",
                             WS_OVERLAPPEDWINDOW, winX, winY, winW, winH,
                             nullptr, nullptr, hInst, nullptr);
    if (!g.main)
        return 1;

    DragAcceptFiles(g.main, TRUE);
    ShowWindow(g.main, SW_SHOW);
    UpdateWindow(g.main);

    ACCEL accels[] = {{FVIRTKEY, VK_F5, ID_RUN},
                      {FVIRTKEY | FCONTROL, 'O', ID_OPEN},
                      {FVIRTKEY | FCONTROL, 'S', ID_SAVE}};
    HACCEL hAccel = CreateAcceleratorTableW(accels, 3);

    if (!openPath.empty())
        loadImage(openPath);
    if (!selectOp.empty())
        selectOpById(selectOp);
    if (runAtStart)
        startRun();

    MSG msg;
    while (GetMessageW(&msg, nullptr, 0, 0) > 0)
    {
        if (!TranslateAcceleratorW(g.main, hAccel, &msg))
        {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
    }
    if (hAccel)
        DestroyAcceleratorTable(hAccel);
    return (int)msg.wParam;
}
