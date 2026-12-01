/* gfx 层独立验证: 字体图集 / 2D 批绘制 / 圆角 / 渐变 */
#include <windows.h>
#include <stdio.h>
#include "../src3/glcore.h"
#include "../src3/gfx.h"

static LRESULT CALLBACK wp(HWND h, UINT m, WPARAM w, LPARAM l) {
    if (m == WM_DESTROY) { PostQuitMessage(0); return 0; }
    return DefWindowProcW(h, m, w, l);
}

int WINAPI wWinMain(HINSTANCE hi, HINSTANCE hp, PWSTR c, int s) {
    (void)hp; (void)c; (void)s;
    SetProcessDPIAware();
    WNDCLASSW wc; memset(&wc, 0, sizeof wc);
    wc.lpfnWndProc = wp; wc.hInstance = hi; wc.lpszClassName = L"gfxtest";
    wc.hCursor = LoadCursor(NULL, IDC_ARROW); wc.style = CS_OWNDC;
    RegisterClassW(&wc);
    HWND hw = CreateWindowW(L"gfxtest", L"gfx 层验证", WS_OVERLAPPEDWINDOW,
                            60, 60, 900, 620, NULL, NULL, hi, NULL);
    HDC dc = GetDC(hw);
    PIXELFORMATDESCRIPTOR pfd; memset(&pfd, 0, sizeof pfd);
    pfd.nSize = sizeof pfd; pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA; pfd.cColorBits = 32; pfd.cDepthBits = 24;
    int pf = ChoosePixelFormat(dc, &pfd);
    SetPixelFormat(dc, pf, &pfd);
    HGLRC rc = wglCreateContext(dc);
    wglMakeCurrent(dc, rc);
    gl_load_wgl(dc);
    if (p_wglCreateContextAttribsARB) {
        int at[] = { WGL_CONTEXT_MAJOR_VERSION_ARB, 3, WGL_CONTEXT_MINOR_VERSION_ARB, 3,
                     WGL_CONTEXT_PROFILE_MASK_ARB, WGL_CONTEXT_CORE_PROFILE_BIT_ARB, 0 };
        HGLRC c2 = p_wglCreateContextAttribsARB(dc, rc, at);
        if (c2) { wglMakeCurrent(dc, c2); wglDeleteContext(rc); rc = c2; }
    }
    if (gl_load()) { MessageBoxW(hw, L"gl_load failed", L"err", MB_OK); return 1; }

    const wchar_t *cs = L"电磁波射线追踪模拟器路径损耗曲线覆盖率平均自由空间参考拟合分箱均值"
                        L"运行仿真停止导出场景城市街区随机建筑室内户型园区频率功率极化叠加"
                        L"垂直水平相干非相干接收网格分辨率太阳方位高度角曝光重置视角俯视";
    if (gfx_font_init(cs)) { MessageBoxW(hw, L"font failed", L"err", MB_OK); return 1; }

    ShowWindow(hw, SW_SHOW);
    UpdateWindow(hw);

    int frames = 0;
    for (;;) {
        MSG m;
        while (PeekMessageW(&m, NULL, 0, 0, PM_REMOVE)) {
            if (m.message == WM_QUIT) goto done;
            TranslateMessage(&m); DispatchMessageW(&m);
        }
        RECT cr; GetClientRect(hw, &cr);
        int W = cr.right, H = cr.bottom;
        glViewport(0, 0, W, H);
        glClearColor(0.05f, 0.06f, 0.08f, 1);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        gfx2_begin(W, H);
        gfx2_round(16, 16, 420, 200, 10, 0.09f, 0.11f, 0.15f, 0.95f);
        gfx2_round_border(16, 16, 420, 200, 10, 1, 0.22f, 0.28f, 0.36f, 1);
        gfx_text(32, 30, L"电磁波射线追踪模拟器", 20, 0.92f, 0.95f, 0.98f, 1);
        gfx_text(32, 62, L"路径损耗 PL (dB) vs 距离 (m)", 14, 0.6f, 0.7f, 0.8f, 1);
        gfx_text(32, 90, L"覆盖率 92.3%  平均 87.4 dB  n=3.42", 13, 0.55f, 0.65f, 0.75f, 1);
        gfx_text(32, 118, L"自由空间参考 · 拟合 · 分箱均值", 13, 0.9f, 0.6f, 0.2f, 1);
        gfx_text(32, 146, L"垂直极化 TE / 水平极化 TM / 相干叠加", 13, 0.4f, 0.8f, 0.9f, 1);
        gfx_text(32, 174, L"ABCdef 0123456789 !@#$%", 13, 0.8f, 0.8f, 0.85f, 1);

        gfx2_grad_v(460, 16, 400, 60, 0.1f, 0.4f, 0.8f, 1, 0.05f, 0.15f, 0.35f, 1);
        gfx_text(476, 36, L"渐变面板 Gradient", 16, 1, 1, 1, 1);

        for (int i = 0; i < 10; i++) {
            float t = i / 9.0f;
            float r, g, b;
            if (t < 0.25f)      { r = 0; g = t / 0.25f; b = 1; }
            else if (t < 0.5f)  { r = 0; g = 1; b = 1 - (t - 0.25f) / 0.25f; }
            else if (t < 0.75f) { r = (t - 0.5f) / 0.25f; g = 1; b = 0; }
            else                { r = 1; g = 1 - (t - 0.75f) / 0.25f; b = 0; }
            gfx2_rect(460 + i * 40, 96, 38, 28, r, g, b, 1);
        }
        gfx_text(460, 132, L"热图色标 蓝→青→绿→黄→红", 13, 0.7f, 0.78f, 0.86f, 1);

        gfx2_circle(500, 200, 26, 0.9f, 0.3f, 0.3f, 1);
        gfx2_ring(580, 200, 26, 4, 0.3f, 0.8f, 0.9f, 1);
        gfx2_line(640, 174, 840, 226, 3, 0.95f, 0.75f, 0.2f, 1);
        gfx2_round(460, 250, 400, 44, 22, 0.15f, 0.5f, 0.9f, 1);
        gfx_text(490, 262, L"圆角按钮 Rounded Button", 15, 1, 1, 1, 1);

        gfx_text(16, 250, L"城市街区 / 随机建筑 / 室内户型 / 园区", 15, 0.85f, 0.88f, 0.92f, 1);
        gfx_text(16, 282, L"太阳方位 高度角 曝光 重置视角 俯视", 15, 0.85f, 0.88f, 0.92f, 1);
        gfx_text(16, 314, L"运行仿真 停止 导出 场景 频率 功率", 15, 0.85f, 0.88f, 0.92f, 1);
        gfx_text(16, 346, L"射线数 最大反射 最大透射 分辨率", 15, 0.85f, 0.88f, 0.92f, 1);

        gfx2_end();
        SwapBuffers(dc);
        frames++;
        if (frames == 3) {
            FILE *f = fopen("gfx_ready.txt", "w");
            if (f) { fprintf(f, "ready %dx%d\n", W, H); fclose(f); }
        }
        Sleep(16);
    }
done:
    gfx_font_free();
    wglMakeCurrent(NULL, NULL);
    wglDeleteContext(rc);
    return 0;
}