#define NOMINMAX
#include <windows.h>
#include <gdiplus.h>
#include <windowsx.h>
#include <algorithm>
#include <vector>
#include <fstream>
#include <filesystem>
#include <iostream>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <io.h>
#include <fcntl.h>
using namespace Gdiplus;
using namespace std;
using Pt = PointF;
using RGB32 = unsigned int;
constexpr int W = 1600, H = 900;
constexpr RGB32 white = 0xffffff, dim = 0x444444;

struct Line {
    int kind;
    vector<Pt> p;
};
struct Box {
    int kind;
    float x, y, a, l, w;
};
struct Frame {
    float t, v, steer;
    vector<Line> lines;
    vector<Box> boxes;
};
string number(float x, int decimals = 1) {
    char s[48];
    snprintf(s, sizeof s, "%.*f", decimals, x);
    return s;
}
Color rgb(RGB32 c, int alpha = 255) { return Color(alpha, c >> 16, (c >> 8) & 255, c & 255); }
struct Canvas {
    Graphics &g;
    void fill(float x, float y, float w, float h, RGB32 c) {
        SolidBrush b(rgb(c));
        g.FillRectangle(&b, x, y, w, h);
    }
    void text(float x, float y, string s, int sz, RGB32 c = white, bool bold = false) {
        Font font(L"Arial", float(sz), bold ? FontStyleBold : FontStyleRegular, UnitPixel);
        SolidBrush b(rgb(c));
        wstring w(s.begin(), s.end());
        g.DrawString(w.c_str(), -1, &font, Pt(x, y), &b);
    }
    void path(const vector<Pt> &p, RGB32 color, float width, int alpha = 255, bool dash = false) {
        if (p.size() < 2)
            return;
        Pen pen(rgb(color, alpha), width);
        pen.SetLineJoin(LineJoinRound);
        if (dash)
            pen.SetDashStyle(DashStyleDash);
        g.DrawLines(&pen, p.data(), int(p.size()));
    }
    void dot(Pt p, float r, RGB32 c) {
        SolidBrush b(rgb(c));
        g.FillEllipse(&b, p.X - r, p.Y - r, 2 * r, 2 * r);
    }
};

#include <sstream>
Frame f;
string caption;
filesystem::path scene;
constexpr RGB32 ink = 0x252525, green = 0x20833e, orange = 0xd95319;
void render(Graphics &g) {
    g.Clear(rgb(white));
    g.SetSmoothingMode(SmoothingModeAntiAlias);
    g.SetTextRenderingHint(TextRenderingHintAntiAliasGridFit);
    Canvas c{g};
    float scale = 17;
    float cx = 830, cy = 455;
    auto p = [&](float x, float y) { return Pt(cx + x * scale, cy - y * scale); };
    int dx = 10;
    for (int i = -4; i <= 4; i++)
        c.text(p(i * dx, 0).X - 14, 818, to_string(i * dx), 21, ink);
    for (int i = -2; i <= 2; i++)
        c.text(58, p(0, i * dx).Y - 12, to_string(i * dx), 21, ink);
    c.text(738, 853, "Longitudinal (m)", 23, ink);
    auto state = g.Save();
    g.TranslateTransform(13, 525);
    g.RotateTransform(-90);
    c.text(0, 0, "Lateral (m)", 23, ink);
    g.Restore(state);
    g.SetClip(RectF(110, 95, 1440, 720));
    for (int i = -4; i <= 4; i++) {
        c.path({p(-60, i * dx), p(60, i * dx)}, 0xe5e5e5, 1);
        c.path({p(i * dx, -40), p(i * dx, 40)}, 0xe5e5e5, 1);
    }
    auto poly = [&](const Line &l) {
        vector<Pt> a;
        for (auto b : l.p)
            a.push_back(p(b.X, b.Y));
        return a;
    };
    for (auto &l : f.lines)
        if (l.kind == 0)
            c.path(poly(l), 0xededed, scale * 3.6f);
    for (auto &l : f.lines) {
        auto a = poly(l);
        switch (l.kind) {
        case 0:
            c.path(a, 0x929292, 1.6, 255, true);
            break;
        case 1:
            c.path(a, 0x686868, 2.3, 255, true);
            break;
        case 2:
            c.path(a, orange, 4);
            for (int i = 0; i < (int)a.size(); i += 5)
                c.dot(a[i], 4, orange);
            break;
        case 5:
            c.path(a, green, 3.7);
            break;
        }
    }
    for (auto b : f.boxes) {
        float u = cos(b.a), v = sin(b.a), a = b.l / 2, d = b.w / 2;
        auto q = [&](float x, float y) { return p(b.x + x * u - y * v, b.y + x * v + y * u); };
        vector<Pt> r = {q(-a, -d), q(a, -d), q(a, d), q(-a, d), q(-a, -d)};
        SolidBrush brush(rgb(!b.kind ? 0xbdbdbd : b.kind == 2 ? 0xd6e9d9 : 0x8bcc99, 218));
        g.FillPolygon(&brush, r.data(), 4);
        c.path(r, ink, 2);
        if (b.kind != 2)
            c.path({q(-a * .32, -d * .64), q(a * .6, 0), q(-a * .32, d * .64)}, ink, 2.6);
    }
    g.ResetClip();
    c.path({{110, 95}, {1550, 95}, {1550, 815}, {110, 815}, {110, 95}}, ink, 1.7);
    c.text(108, 27, caption, 30, ink);
    c.text(575, 32, "t = " + number(f.t, 2) + " s       v = " + number(f.v * 3.6) + " km/h", 25, ink);
    c.text(1130, 32,
           "Wheel = " + number(f.steer * 57.296) + " deg",
           24, ink);
    c.fill(126, 110, 247, 109, white);
    for (int i = 0; i < 3; i++) {
        float y = 130 + i * 33;
        c.path({{144, y}, {196, y}}, i == 0 ? green : i == 1 ? orange : 0x686868, 3, 255, i == 2);
        c.text(208, y - 13,
               i == 0   ? "Driven"
               : i == 1 ? "Plan"
                        : ("Route"),
               21, ink);
    }
}
vector<BYTE> pixels(W * H * 4);
void paint() {
    Bitmap bmp(W, H, W * 4, PixelFormat32bppRGB, pixels.data());
    Graphics g(&bmp);
    render(g);
}
void save() {
    paint();
    Bitmap bmp(W, H, W * 4, PixelFormat32bppRGB, pixels.data());
    CLSID png = {0x557cf406, 0x1a04, 0x11d3, {0x9a, 0x73, 0, 0, 0xf8, 0x1e, 0xf3, 0x2e}};
    wstring name =
        wstring(L"frame-") + to_wstring(lround(f.t * 1000)) + L".png";
    if (bmp.Save((scene / name).c_str(), &png, nullptr) != Ok)
        throw runtime_error("PNG write failed");
}

bool readFrame(string row) {
    const auto tab = row.find('\t');
    if (tab != string::npos) {
        const filesystem::path folder(u8string(row.begin(), row.begin() + tab));
        if (folder.has_parent_path() || folder == "." || folder == "..")
            return false;
        scene = folder;
        caption = row.substr(0, min(tab, row.find("__")));
        row.erase(0, tab + 1);
    }
    istringstream s(row);
    int nl, nb;
    if (!(s >> f.t >> f.v >> f.steer >> nl >> nb))
        return false;
    f.lines.resize(nl);
    f.boxes.resize(nb);
    for (auto &l : f.lines) {
        int n;
        if (!(s >> l.kind >> n))
            return false;
        l.p.resize(n);
        for (auto &a : l.p)
            s >> a.X >> a.Y;
    }
    for (auto &b : f.boxes)
        s >> b.kind >> b.x >> b.y >> b.a >> b.l >> b.w;
    return bool(s);
}
LRESULT CALLBACK events(HWND win, UINT msg, WPARAM w, LPARAM l) {
    RECT r;
    GetClientRect(win, &r);
    float factor = min(float(r.right) / W, float(r.bottom) / H);
    int width = int(W * factor), height = int(H * factor), x0 = (r.right - width) / 2,
        y0 = (r.bottom - height) / 2;
    switch (msg) {
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    case WM_KEYDOWN:
        if (w == 'S' && !scene.empty())
            save();
        return 0;
    case WM_TIMER: {
        static string pending;
        auto pipe = GetStdHandle(STD_INPUT_HANDLE);
        DWORD n;
        if (!PeekNamedPipe(pipe, nullptr, 0, nullptr, &n, nullptr)) {
            DestroyWindow(win);
            return 0;
        }
        if (!n)
            return 0;
        string data(n, ' ');
        if (!ReadFile(pipe, data.data(), n, &n, nullptr))
            return 0;
        pending.append(data.data(), n);
        auto end = pending.rfind('\n');
        if (end != string::npos) {
            auto begin = pending.rfind('\n', end - 1);
            if (readFrame(pending.substr(begin + 1, end - begin - 1)))
                InvalidateRect(win, nullptr, FALSE);
            pending.erase(0, end + 1);
        }
        return 0;
    }
    case WM_PAINT: {
        PAINTSTRUCT ps;
        auto dc = BeginPaint(win, &ps);
        paint();
        BITMAPINFO bi{};
        bi.bmiHeader = {sizeof(BITMAPINFOHEADER), W, -H, 1, 32, BI_RGB};
        StretchDIBits(dc, x0, y0, width, height, 0, 0, W, H, pixels.data(), &bi, DIB_RGB_COLORS, SRCCOPY);
        EndPaint(win, &ps);
        return 0;
    }

    default:
        return DefWindowProcW(win, msg, w, l);
    }
}
int main(int argc, char **argv) {
    caption=argc>1?argv[1]:"";
    SetProcessDPIAware();
    ULONG_PTR token;
    GdiplusStartupInput boot;
    if (GdiplusStartup(&token, &boot, nullptr) != Ok)
        return 1;
    if (argc > 2 && string(argv[2]) == "--capture") {
        _setmode(_fileno(stdout), _O_BINARY);
        string line;
        int i = 0;
        while (getline(cin, line)) {
            if (!readFrame(line))
                return 2;
            if (any_of(argv + 3, argv + argc, [i](const char* arg) { return i == atoi(arg); }))
                save();
            paint();
            if (fwrite(pixels.data(), 1, pixels.size(), stdout) != pixels.size())
                return 3;
            i++;
        }
    } else {
        WNDCLASSW wc{};
        wc.lpfnWndProc = events;
        wc.hInstance = GetModuleHandle(nullptr);
        wc.lpszClassName = L"PlantFigure";
        wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
        wc.hbrBackground = (HBRUSH)GetStockObject(WHITE_BRUSH);
        wc.style = CS_HREDRAW | CS_VREDRAW;
        RegisterClassW(&wc);
        HWND win = CreateWindowW(wc.lpszClassName, L"sim_city", WS_OVERLAPPEDWINDOW,
                                 CW_USEDEFAULT, CW_USEDEFAULT, 1120, 670, nullptr, nullptr, wc.hInstance,
                                 nullptr);
        if (!win)
            return 4;
        SetTimer(win, 1, 16, nullptr);
        ShowWindow(win, SW_SHOW);
        MSG msg;
        while (GetMessageW(&msg, nullptr, 0, 0) > 0) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
    }
    GdiplusShutdown(token);
}
