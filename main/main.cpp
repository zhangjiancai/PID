// =============================================================================
// 文件: main.cpp
// 功能: 原生 Windows PID 控制器模拟器（Win32 + GDI+）
// 特性:
//   - 实时调节 Kp, Ki, Kd（滑块）
//   - 显示设定值、过程变量、控制输出三条曲线
//   - 自动 Y 轴缩放 + 网格线，使响应变化更明显
//   - 固定时间窗口（10秒），数据向左滚动
//   - 支持 Pause / Resume / Reset 操作
//   - 双缓冲绘图，消除闪烁
//   - 高 DPI 感知（Per-Monitor V2）
//
// 编译要求:
//   - Visual Studio 2019+
//   - 项目属性 → 链接器 → 输入 → 附加依赖项:
//         gdiplus.lib comctl32.lib ole32.lib shcore.lib
// =============================================================================

#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#define _CRT_SECURE_NO_WARNINGS

#include <windows.h>
#include <commctrl.h>
#include <objbase.h>
#include <gdiplus.h>
#include <shcore.h> // For SetProcessDpiAwarenessContext
#include <vector>
#include <algorithm>
#include <cmath>
#include <cassert>

#pragma comment(lib, "gdiplus.lib")
#pragma comment(lib, "comctl32.lib")
#pragma comment(lib, "ole32.lib")
#pragma comment(lib, "shcore.lib") // Required for DPI awareness

using namespace Gdiplus;
using Gdiplus::GdiplusStartupInput;

// ========================
// 全局常量
// ========================
constexpr float SIM_DT = 0.05f;           ///< 仿真步长（秒）
constexpr float TIME_WINDOW = 10.0f;      ///< 图表时间窗口（秒）
constexpr float INTEGRAL_LIMIT = 10.0f;   ///< 积分项限幅

// 窗口设计尺寸
constexpr int DESIGN_WIDTH = 1000;
constexpr int DESIGN_HEIGHT = 600;
// 最小窗口尺寸（逻辑像素）
constexpr int MIN_WINDOW_WIDTH = 600;
constexpr int MIN_WINDOW_HEIGHT = 400;

// ========================
// 全局变量
// ========================
HWND g_hwndKp = nullptr;
HWND g_hwndKi = nullptr;
HWND g_hwndKd = nullptr;
HWND g_hwndSetpoint = nullptr;
HWND g_hwndTau = nullptr;
HWND g_hwndResetBtn = nullptr;
HWND g_hwndPauseBtn = nullptr;
HWND g_hwndChart = nullptr;
HWND g_hwndKpValue = nullptr;
HWND g_hwndKiValue = nullptr;
HWND g_hwndKdValue = nullptr;
HWND g_hwndSetpointValue = nullptr;
HWND g_hwndTauValue = nullptr;
HFONT g_hFont = nullptr;
// 静态文本标签句柄
HWND g_hwndKpLabel = nullptr;
HWND g_hwndKiLabel = nullptr;
HWND g_hwndKdLabel = nullptr;
HWND g_hwndSetpointLabel = nullptr;
HWND g_hwndTauLabel = nullptr;


// DPI 缩放因子
float g_scaleX = 1.0f;
float g_scaleY = 1.0f;

// PID 参数
float g_Kp = 1.0f;
float g_Ki = 0.1f;
float g_Kd = 0.01f;
float g_setpoint = 1.0f;
float g_plantTau = 1.0f;

// PID 内部状态
float g_integral = 0.0f;
float g_prevError = 0.0f;

// 被控对象状态
float g_plantX = 0.0f;

// 仿真控制
bool g_isPaused = true;
float g_simTime = 0.0f;

// 数据缓存（同步更新，长度始终一致）
std::vector<float> g_timeVals;
std::vector<float> g_pvVals;
std::vector<float> g_spVals;
std::vector<float> g_uVals;

// ========================
// 函数声明
// ========================
float ComputePID(float setpoint, float pv);
void UpdatePlant(float u);
void ResetSimulation();
void UpdateParamsFromSliders();
void DrawChart(HDC hdc, const RECT& rc);

// ========================
// PID 控制器计算函数
// 使用带积分限幅的增量式 PID 算法
// ========================
float ComputePID(float setpoint, float pv) {
    const float error = setpoint - pv;
    g_integral += error * SIM_DT;
    g_integral = std::clamp(g_integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
    const float derivative = (error - g_prevError) / SIM_DT;
    const float u = g_Kp * error + g_Ki * g_integral + g_Kd * derivative;
    g_prevError = error;
    return u;
}

// ========================
// 更新一阶惯性被控对象: dx/dt = (-x + u) / tau
// ========================
void UpdatePlant(float u) {
    g_plantX += ((-g_plantX + u) / g_plantTau) * SIM_DT;
}

// ========================
// 重置整个仿真状态
// ========================
void ResetSimulation() {
    g_integral = 0.0f;
    g_prevError = 0.0f;
    g_plantX = 0.0f;
    g_simTime = 0.0f;
    g_isPaused = true;

    g_timeVals.clear();
    g_pvVals.clear();
    g_spVals.clear();
    g_uVals.clear();

    if (IsWindow(g_hwndPauseBtn)) {
        SetWindowText(g_hwndPauseBtn, L"Resume");
    }

    // 重置滑块位置
    if (IsWindow(g_hwndKp)) SendMessage(g_hwndKp, TBM_SETPOS, TRUE, 10);
    if (IsWindow(g_hwndKi)) SendMessage(g_hwndKi, TBM_SETPOS, TRUE, 10);
    if (IsWindow(g_hwndKd)) SendMessage(g_hwndKd, TBM_SETPOS, TRUE, 10);
    if (IsWindow(g_hwndSetpoint)) SendMessage(g_hwndSetpoint, TBM_SETPOS, TRUE, 100);
    if (IsWindow(g_hwndTau)) SendMessage(g_hwndTau, TBM_SETPOS, TRUE, 100);

    UpdateParamsFromSliders();
}

// ========================
// 从滑块读取参数并更新全局变量与显示文本
// ========================
void UpdateParamsFromSliders() {
    // 安全检查所有相关窗口是否有效
    if (!IsWindow(g_hwndKp) || !IsWindow(g_hwndKi) || !IsWindow(g_hwndKd) ||
        !IsWindow(g_hwndSetpoint) || !IsWindow(g_hwndTau) ||
        !IsWindow(g_hwndKpValue) || !IsWindow(g_hwndKiValue) ||
        !IsWindow(g_hwndKdValue) || !IsWindow(g_hwndSetpointValue) ||
        !IsWindow(g_hwndTauValue)) {
        return;
    }

    g_Kp = static_cast<float>(SendMessage(g_hwndKp, TBM_GETPOS, 0, 0)) / 10.0f;
    g_Ki = static_cast<float>(SendMessage(g_hwndKi, TBM_GETPOS, 0, 0)) / 100.0f;
    g_Kd = static_cast<float>(SendMessage(g_hwndKd, TBM_GETPOS, 0, 0)) / 1000.0f;
    g_setpoint = static_cast<float>(SendMessage(g_hwndSetpoint, TBM_GETPOS, 0, 0)) / 100.0f;
    g_plantTau = std::max(0.01f, static_cast<float>(SendMessage(g_hwndTau, TBM_GETPOS, 0, 0)) / 100.0f);

    auto UpdateLabel = [](HWND hwnd, const wchar_t* format, float value) {
        wchar_t buf[32];
        swprintf_s(buf, format, value);
        SetWindowText(hwnd, buf);
        };

    UpdateLabel(g_hwndKpValue, L"%.2f", g_Kp);
    UpdateLabel(g_hwndKiValue, L"%.2f", g_Ki);
    UpdateLabel(g_hwndKdValue, L"%.3f", g_Kd);
    UpdateLabel(g_hwndSetpointValue, L"%.2f", g_setpoint);
    UpdateLabel(g_hwndTauValue, L"%.2f", g_plantTau);
}
/**
 * @brief 将设计分辨率下的坐标/尺寸转换为当前窗口的实际值
 */
inline int ToActualX(int x) { return static_cast<int>(x * g_scaleX + 0.5f); }
inline int ToActualY(int y) { return static_cast<int>(y * g_scaleY + 0.5f); }
inline int ToActualWidth(int w) { return static_cast<int>(w * g_scaleX + 0.5f); }
inline int ToActualHeight(int h) { return static_cast<int>(h * g_scaleY + 0.5f); }
/**
 * @brief 根据当前窗口尺寸更新所有控件位置和大小
 */
void UpdateLayout(HWND hwnd) {
    RECT rc;
    if (!GetClientRect(hwnd, &rc)) return;

    const int width = rc.right - rc.left;
    const int height = rc.bottom - rc.top;

    // 计算缩放因子（基于设计分辨率）
    g_scaleX = static_cast<float>(width) / DESIGN_WIDTH;
    g_scaleY = static_cast<float>(height) / DESIGN_HEIGHT;

    // 宏简化代码
#define SET_POS(h, x, y, w, hgt) \
    if (IsWindow(h)) SetWindowPos(h, nullptr, \
        ToActualX(x), ToActualY(y), \
        ToActualWidth(w), ToActualHeight(hgt), \
        SWP_NOZORDER | SWP_NOACTIVATE)

    // 滑块（原始位置: x=20, y=40/90/140/250/300, w=200, h=30）
    SET_POS(g_hwndKp, 20, 40, 200, 30);
    SET_POS(g_hwndKi, 20, 90, 200, 30);
    SET_POS(g_hwndKd, 20, 140, 200, 30);
    SET_POS(g_hwndSetpoint, 20, 250, 200, 30);
    SET_POS(g_hwndTau, 20, 300, 200, 30);

    // 静态文本标签（宽50-80，高20）
    SET_POS(g_hwndKpValue, 100, 20, 60, 20);
    SET_POS(g_hwndKiValue, 100, 70, 60, 20);
    SET_POS(g_hwndKdValue, 100, 120, 60, 20);
    SET_POS(g_hwndSetpointValue, 100, 230, 60, 20);
    SET_POS(g_hwndTauValue, 100, 280, 60, 20);

    // 静态文本标签（宽50-80，高20）
    SET_POS(g_hwndKpLabel, 20, 20, 50, 20);
    SET_POS(g_hwndKiLabel, 20, 70, 50, 20);
    SET_POS(g_hwndKdLabel, 20, 120, 50, 20);
    SET_POS(g_hwndSetpointLabel, 20, 230, 80, 20);
    SET_POS(g_hwndTauLabel, 20, 280, 50, 20);

    // 按钮
    SET_POS(g_hwndResetBtn, 20, 170, 150, 30);
    SET_POS(g_hwndPauseBtn, 20, 200, 150, 30);

    // 图表（原始: x=250, y=20, w=620, h=420）
    SET_POS(g_hwndChart, 250, 20, 620, 420);

#undef SET_POS

    // 强制立即重绘图表，避免缩放重影
    if (IsWindow(g_hwndChart)) {
        RedrawWindow(g_hwndChart, nullptr, nullptr,
            RDW_INVALIDATE | RDW_UPDATENOW | RDW_ERASE);
    }
}

// ========================
// 绘制图表（双缓冲 + 抗锯齿）
// ========================
void DrawChart(HDC hdc, const RECT& rc) {
    if (!hdc || IsRectEmpty(&rc)) return;

    const int width = rc.right - rc.left;
    const int height = rc.bottom - rc.top;
    if (width <= 0 || height <= 0) return;

    HDC hMemDC = CreateCompatibleDC(hdc);
    if (!hMemDC) return;

    HBITMAP hBitmap = CreateCompatibleBitmap(hdc, width, height);
    if (!hBitmap) {
        DeleteDC(hMemDC);
        return;
    }

    HBITMAP hOldBitmap = (HBITMAP)SelectObject(hMemDC, hBitmap);
    if (!hOldBitmap) {
        DeleteObject(hBitmap);
        DeleteDC(hMemDC);
        return;
    }

    Graphics graphics(hMemDC);
    graphics.SetSmoothingMode(SmoothingModeAntiAlias);

    // 背景
    SolidBrush bgBrush(Color(30, 30, 30));
    graphics.FillRectangle(&bgBrush, 0.0f, 0.0f, static_cast<REAL>(width), static_cast<REAL>(height));

    if (!g_pvVals.empty()) {
        // 数据一致性断言（仅调试）
        assert(g_timeVals.size() == g_pvVals.size());
        assert(g_timeVals.size() == g_spVals.size());
        assert(g_timeVals.size() == g_uVals.size());

        // 动态 Y 轴范围
        float yMin = 0.0f;
        float yMax = 2.0f;

        float minVal = *std::min_element(g_pvVals.begin(), g_pvVals.end());
        float maxVal = *std::max_element(g_pvVals.begin(), g_pvVals.end());
        maxVal = std::max(maxVal, g_setpoint);
        if (!g_uVals.empty()) {
            maxVal = std::max(maxVal, *std::max_element(g_uVals.begin(), g_uVals.end()));
        }

        const float margin = std::max(0.1f, (maxVal - minVal) * 0.1f);
        yMin = std::max(0.0f, minVal - margin);
        yMax = maxVal + margin;

        // 时间窗口
        const float tStart = g_simTime - TIME_WINDOW;
        const float tEnd = g_simTime;
        const float timeRange = (tEnd - tStart < 1e-5f) ? 1.0f : (tEnd - tStart);

        // 坐标映射
        auto mapX = [&](float t) -> REAL {
            return 10.0f + ((t - tStart) / timeRange) * static_cast<REAL>(width - 20);
            };
        auto mapY = [&](float y) -> REAL {
            return static_cast<REAL>(height) - 10.0f - ((y - yMin) / (yMax - yMin)) * static_cast<REAL>(height - 20);
            };

        // 网格线
        Pen gridPen(Color(80, 80, 80), 1.0f);
        constexpr int GRID_LINES = 4;
        for (int i = 1; i < GRID_LINES; ++i) {
            const float yVal = yMin + (yMax - yMin) * i / static_cast<float>(GRID_LINES);
            const REAL yScreen = mapY(yVal);
            graphics.DrawLine(&gridPen, 10.0f, yScreen, static_cast<REAL>(width - 10), yScreen);
        }

        // Y 轴标签
        FontFamily fontFamily(L"Segoe UI");
        Font labelFont(&fontFamily, 9, FontStyleRegular, UnitPixel);
        SolidBrush textBrush(Color::White);
        for (int i = 0; i <= 4; ++i) {
            const float yVal = yMin + (yMax - yMin) * i / 4.0f;
            const REAL yScreen = mapY(yVal);
            wchar_t label[32];
            swprintf_s(label, L"%.2f", yVal);
            graphics.DrawString(label, -1, &labelFont, PointF(0.0f, yScreen - 6.0f), &textBrush);
        }

        // X 轴标签
        StringFormat format;
        format.SetAlignment(StringAlignmentCenter);
        for (int i = 0; i <= 5; ++i) {
            const float tVal = tStart + timeRange * i / 5.0f;
            const REAL xScreen = mapX(tVal);
            wchar_t label[32];
            swprintf_s(label, L"%.1fs", tVal);
            RectF layout(xScreen - 20.0f, static_cast<REAL>(height) - 20.0f, 40.0f, 20.0f);
            graphics.DrawString(label, -1, &labelFont, layout, &format, &textBrush);
        }

        // 曲线绘制
        Pen spPen(Color(0, 255, 0), 2.0f);       // Setpoint
        Pen pvPen(Color(0, 150, 255), 2.0f);     // Process Variable
        Pen uPen(Color(255, 50, 50), 1.5f);      // Control Output

        for (size_t i = 1; i < g_pvVals.size(); ++i) {
            graphics.DrawLine(&spPen, mapX(g_timeVals[i - 1]), mapY(g_spVals[i - 1]), mapX(g_timeVals[i]), mapY(g_spVals[i]));
            graphics.DrawLine(&pvPen, mapX(g_timeVals[i - 1]), mapY(g_pvVals[i - 1]), mapX(g_timeVals[i]), mapY(g_pvVals[i]));
            graphics.DrawLine(&uPen, mapX(g_timeVals[i - 1]), mapY(g_uVals[i - 1]), mapX(g_timeVals[i]), mapY(g_uVals[i]));
        }

        // 边框
        Pen borderPen(Color(100, 100, 100));
        graphics.DrawRectangle(&borderPen, 10.0f, 10.0f, static_cast<REAL>(width - 20), static_cast<REAL>(height - 20));
    }

    // 图例
    {
        const REAL legendX = static_cast<REAL>(width - 160);
        const REAL legendY = 20.0f;
        const REAL lineHeight = 24.0f;

        SolidBrush legendBg(Color(40, 40, 40));
        graphics.FillRectangle(&legendBg, legendX, legendY, 150.0f, lineHeight * 3.0f + 10.0f);

        Pen greenPen(Color(0, 255, 0), 2.0f);
        Pen bluePen(Color(0, 150, 255), 2.0f);
        Pen redPen(Color(255, 50, 50), 1.5f);

        graphics.DrawLine(&greenPen, legendX + 10, legendY + 15, legendX + 40, legendY + 15);
        graphics.DrawLine(&bluePen, legendX + 10, legendY + 15 + lineHeight, legendX + 40, legendY + 15 + lineHeight);
        graphics.DrawLine(&redPen, legendX + 10, legendY + 15 + 2 * lineHeight, legendX + 40, legendY + 15 + 2 * lineHeight);
        
        FontFamily fontFamily(L"Segoe UI");
        SolidBrush textBrush(Color::White);
        Font legendFont(&fontFamily, 12, FontStyleRegular, UnitPixel);
        graphics.DrawString(L"Setpoint", -1, &legendFont, PointF(legendX + 50, legendY + 5), &textBrush);
        graphics.DrawString(L"Process Variable", -1, &legendFont, PointF(legendX + 50, legendY + 5 + lineHeight), &textBrush);
        graphics.DrawString(L"Control Output", -1, &legendFont, PointF(legendX + 50, legendY + 5 + 2 * lineHeight), &textBrush);
    }

    // 双缓冲输出
    BitBlt(hdc, rc.left, rc.top, width, height, hMemDC, 0, 0, SRCCOPY);

    // 清理
    SelectObject(hMemDC, hOldBitmap);
    DeleteObject(hBitmap);
    DeleteDC(hMemDC);
}

// ========================
// 主窗口消息处理
// ========================
LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
    case WM_CREATE: {
        InitCommonControls();
        int dpi = GetDpiForWindow(hwnd);
        int fontSize = MulDiv(16, dpi, 96); // 16 是 96 DPI 下的字号
        g_hFont = CreateFont(fontSize, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
            DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
            DEFAULT_QUALITY, DEFAULT_PITCH, L"Segoe UI");

        // 创建控件
        g_hwndKp = CreateWindow(TRACKBAR_CLASS, L"", WS_CHILD | WS_VISIBLE | TBS_AUTOTICKS,
            20, 40, 200, 30, hwnd, nullptr, nullptr, nullptr);
        g_hwndKi = CreateWindow(TRACKBAR_CLASS, L"", WS_CHILD | WS_VISIBLE | TBS_AUTOTICKS,
            20, 90, 200, 30, hwnd, nullptr, nullptr, nullptr);
        g_hwndKd = CreateWindow(TRACKBAR_CLASS, L"", WS_CHILD | WS_VISIBLE | TBS_AUTOTICKS,
            20, 140, 200, 30, hwnd, nullptr, nullptr, nullptr);
        g_hwndSetpoint = CreateWindow(TRACKBAR_CLASS, L"", WS_CHILD | WS_VISIBLE | TBS_AUTOTICKS,
            20, 250, 200, 30, hwnd, nullptr, nullptr, nullptr);
        g_hwndTau = CreateWindow(TRACKBAR_CLASS, L"", WS_CHILD | WS_VISIBLE | TBS_AUTOTICKS,
            20, 300, 200, 30, hwnd, nullptr, nullptr, nullptr);

        // 设置滑块范围
        SendMessage(g_hwndKp, TBM_SETRANGE, TRUE, MAKELONG(0, 100));
        SendMessage(g_hwndKi, TBM_SETRANGE, TRUE, MAKELONG(0, 100));
        SendMessage(g_hwndKd, TBM_SETRANGE, TRUE, MAKELONG(0, 100));
        SendMessage(g_hwndSetpoint, TBM_SETRANGE, TRUE, MAKELONG(0, 200));
        SendMessage(g_hwndTau, TBM_SETRANGE, TRUE, MAKELONG(1, 500));

        // 初始位置
        SendMessage(g_hwndKp, TBM_SETPOS, TRUE, 10);
        SendMessage(g_hwndKi, TBM_SETPOS, TRUE, 10);
        SendMessage(g_hwndKd, TBM_SETPOS, TRUE, 10);
        SendMessage(g_hwndSetpoint, TBM_SETPOS, TRUE, 100);
        SendMessage(g_hwndTau, TBM_SETPOS, TRUE, 100);

        // 标签
        g_hwndKpLabel = CreateWindow(L"STATIC", L"Kp:", WS_CHILD | WS_VISIBLE, 20, 20, 50, 20, hwnd, nullptr, nullptr, nullptr);
        g_hwndKiLabel = CreateWindow(L"STATIC", L"Ki:", WS_CHILD | WS_VISIBLE, 20, 70, 50, 20, hwnd, nullptr, nullptr, nullptr);
        g_hwndKdLabel = CreateWindow(L"STATIC", L"Kd:", WS_CHILD | WS_VISIBLE, 20, 120, 50, 20, hwnd, nullptr, nullptr, nullptr);
        g_hwndSetpointLabel = CreateWindow(L"STATIC", L"Setpoint:", WS_CHILD | WS_VISIBLE, 20, 230, 80, 20, hwnd, nullptr, nullptr, nullptr);
        g_hwndTauLabel = CreateWindow(L"STATIC", L"Tau:", WS_CHILD | WS_VISIBLE, 20, 280, 50, 20, hwnd, nullptr, nullptr, nullptr);

        // 设置字体
        if (g_hFont) {
            SendMessage(g_hwndKpLabel, WM_SETFONT, (WPARAM)g_hFont, TRUE);
            SendMessage(g_hwndKiLabel, WM_SETFONT, (WPARAM)g_hFont, TRUE);
            SendMessage(g_hwndKdLabel, WM_SETFONT, (WPARAM)g_hFont, TRUE);
            SendMessage(g_hwndSetpointLabel, WM_SETFONT, (WPARAM)g_hFont, TRUE);
            SendMessage(g_hwndTauLabel, WM_SETFONT, (WPARAM)g_hFont, TRUE);
        }


        // 数值显示
        g_hwndKpValue = CreateWindow(L"STATIC", L"1.00", WS_CHILD | WS_VISIBLE, 100, 20, 60, 20, hwnd, nullptr, nullptr, nullptr);
        g_hwndKiValue = CreateWindow(L"STATIC", L"0.10", WS_CHILD | WS_VISIBLE, 100, 70, 60, 20, hwnd, nullptr, nullptr, nullptr);
        g_hwndKdValue = CreateWindow(L"STATIC", L"0.01", WS_CHILD | WS_VISIBLE, 100, 120, 60, 20, hwnd, nullptr, nullptr, nullptr);
        g_hwndSetpointValue = CreateWindow(L"STATIC", L"1.00", WS_CHILD | WS_VISIBLE, 100, 230, 60, 20, hwnd, nullptr, nullptr, nullptr);
        g_hwndTauValue = CreateWindow(L"STATIC", L"1.00", WS_CHILD | WS_VISIBLE, 100, 280, 60, 20, hwnd, nullptr, nullptr, nullptr);

        // 按钮
        g_hwndResetBtn = CreateWindow(L"BUTTON", L"Reset Simulation", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
            20, 170, 150, 30, hwnd, (HMENU)100, nullptr, nullptr);
        g_hwndPauseBtn = CreateWindow(L"BUTTON", L"Resume", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
            20, 200, 150, 30, hwnd, (HMENU)101, nullptr, nullptr);

        // 图表区域
        g_hwndChart = CreateWindow(L"STATIC", L"", WS_CHILD | WS_VISIBLE | SS_OWNERDRAW,
            250, 20, 620, 420, hwnd, (HMENU)200, nullptr, nullptr);

        // 初始化显示
        UpdateParamsFromSliders();

        // 启动定时器
        SetTimer(hwnd, 1, 20, nullptr); // 50 Hz

        // 设置字体
        if (g_hFont) {
            SendMessage(g_hwndKp, WM_SETFONT, (WPARAM)g_hFont, TRUE);
            SendMessage(g_hwndKi, WM_SETFONT, (WPARAM)g_hFont, TRUE);
            SendMessage(g_hwndKd, WM_SETFONT, (WPARAM)g_hFont, TRUE);
        }

        UpdateLayout(hwnd);
        
        break;
    }

    case WM_HSCROLL:
        UpdateParamsFromSliders();
        InvalidateRect(g_hwndChart, nullptr, TRUE);
        break;

    case WM_COMMAND: {
        const int id = LOWORD(wParam);
        if (id == 100) {
            ResetSimulation();
            InvalidateRect(g_hwndChart, nullptr, TRUE);
        }
        else if (id == 101) {
            g_isPaused = !g_isPaused;
            SetWindowText(g_hwndPauseBtn, g_isPaused ? L"Resume" : L"Pause");
            if (!g_isPaused) {
                InvalidateRect(g_hwndChart, nullptr, TRUE);
            }
        }
        break;
    }

    case WM_TIMER:
        if (wParam == 1 && !g_isPaused) {
            UpdateParamsFromSliders();

            const float u = ComputePID(g_setpoint, g_plantX);
            UpdatePlant(u);

            g_timeVals.push_back(g_simTime);
            g_pvVals.push_back(g_plantX);
            g_spVals.push_back(g_setpoint);
            g_uVals.push_back(u);
            g_simTime += SIM_DT;

            // 保留最近 TIME_WINDOW 秒数据
            while (!g_timeVals.empty() && g_timeVals.front() < g_simTime - TIME_WINDOW) {
                g_timeVals.erase(g_timeVals.begin());
                g_pvVals.erase(g_pvVals.begin());
                g_spVals.erase(g_spVals.begin());
                g_uVals.erase(g_uVals.begin());
            }

            InvalidateRect(g_hwndChart, nullptr, TRUE);
        }
        break;

    case WM_DRAWITEM: {
        const DRAWITEMSTRUCT* dis = reinterpret_cast<DRAWITEMSTRUCT*>(lParam);
        if (dis->CtlID == 200) {
            DrawChart(dis->hDC, dis->rcItem);
        }
        break;
    }

    case WM_ERASEBKGND:
        return DefWindowProc(hwnd, msg, wParam, lParam);

    case WM_DESTROY:
        KillTimer(hwnd, 1);
        if (g_hFont) DeleteObject(g_hFont);
        PostQuitMessage(0);
        break;

    case WM_SIZE:
		if (wParam != SIZE_MINIMIZED) { // 窗口大小改变
            UpdateLayout(hwnd);
        }
        break;

	case WM_GETMINMAXINFO: { // 设置最小窗口尺寸
        LPMINMAXINFO mmi = (LPMINMAXINFO)lParam;
        mmi->ptMinTrackSize.x = MIN_WINDOW_WIDTH;
        mmi->ptMinTrackSize.y = MIN_WINDOW_HEIGHT;
        return 0;
    }
    default:
        return DefWindowProc(hwnd, msg, wParam, lParam);
    }
    return 0;
}

// ========================
// 程序入口
// ========================
int WINAPI WinMain(_In_ HINSTANCE hInstance,
    _In_opt_ HINSTANCE hPrevInstance,
    _In_ LPSTR lpCmdLine,
    _In_ int nCmdShow) {
    // 启用高 DPI 感知（Windows 10 v1703+）
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);

    // 初始化 GDI+
    GdiplusStartupInput gdiplusStartupInput;
    ULONG_PTR gdiplusToken;
    GdiplusStartup(&gdiplusToken, &gdiplusStartupInput, nullptr);

    // 注册窗口类
    WNDCLASSEX wc = { 0 };
    wc.cbSize = sizeof(WNDCLASSEX);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = WndProc;
    wc.hInstance = hInstance;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = (HBRUSH)(COLOR_WINDOW + 1);
    wc.lpszClassName = L"PIDSimulatorClass";

    RegisterClassEx(&wc);

    // 创建主窗口
    HWND hwnd = CreateWindow(
        wc.lpszClassName,
        L"PID Controller Simulator - Native Win32",
        WS_OVERLAPPEDWINDOW, // ← 允许最大化、拖拽边缘
        CW_USEDEFAULT, CW_USEDEFAULT,
        DESIGN_WIDTH, DESIGN_HEIGHT,
        nullptr, nullptr, hInstance, nullptr
    );

    ShowWindow(hwnd, nCmdShow);
    UpdateWindow(hwnd);

    // 消息循环
    MSG msg = {};
    while (GetMessage(&msg, nullptr, 0, 0)) {
        TranslateMessage(&msg);
        DispatchMessage(&msg);
    }

    GdiplusShutdown(gdiplusToken);
    return (int)msg.wParam;
}
