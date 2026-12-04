/* main_glfw.inc — Linux / macOS 入口 (P8): GLFW 窗口 + OpenGL 3.3 core, 与 Win32 入口共用
 * studio_init_imgui_fonts / studio_init_state / studio_frame_body / studio_shutdown_common / on_app_message。
 * 由 studio_app.cpp 在 !_WIN32 时包含 (需要访问其中的静态状态)。
 *   em3d_studio                  正常启动
 *   em3d_studio --smoke N [--shot out.ppm]   渲染 N 帧后退出 (CI 在 Xvfb 下用它验证 GUI 能启动、能出画面)
 *   em3d_studio --anim ID [--seed N] --record DIR   运行动画 ID, 把时间轴窗口逐帧录成 DIR/frame_*.png 后退出 (P10) */
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <time.h>

static void glfw_err_cb(int code, const char *msg) { fprintf(stderr, "[glfw] %d: %s\n", code, msg); }
static void *glfw_loader(const char *name) { return (void *)glfwGetProcAddress(name); }

static double mono_seconds() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}

/* 读回默认帧缓冲写 PPM, 返回非背景色像素占比 (smoke 测试用来确认确实画出了 UI) */
static double write_ppm_shot(const char *path, int w, int h) {
    std::vector<unsigned char> px((size_t)w * h * 4);
    typedef void (*PFN_READ)(GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void *);
    PFN_READ rd = (PFN_READ)glfwGetProcAddress("glReadPixels");
    if (!rd) return -1.0;
    rd(0, 0, w, h, 0x1908 /* GL_RGBA */, 0x1401 /* GL_UNSIGNED_BYTE */, px.data());
    size_t nonbg = 0;
    for (size_t i = 0; i < (size_t)w * h; i++) {
        const unsigned char *q = &px[i * 4];
        if (abs(q[0] - 10) + abs(q[1] - 13) + abs(q[2] - 21) > 24) nonbg++;
    }
    if (path) {
        FILE *f = fopen(path, "wb");
        if (f) {
            fprintf(f, "P6\n%d %d\n255\n", w, h);
            for (int y = h - 1; y >= 0; y--)
                for (int x = 0; x < w; x++) fwrite(&px[((size_t)y * w + x) * 4], 1, 3, f);
            fclose(f);
        }
    }
    return (double)nonbg / ((double)w * h);
}

int main(int argc, char **argv) {
    int smoke = 0;
    const char *shot = nullptr, *anim_id = nullptr, *rec_dir = nullptr;
    unsigned long long anim_seed = 1;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--smoke") && i + 1 < argc) smoke = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--anim") && i + 1 < argc) anim_id = argv[++i];
        else if (!strcmp(argv[i], "--seed") && i + 1 < argc) anim_seed = strtoull(argv[++i], NULL, 0);
        else if (!strcmp(argv[i], "--record") && i + 1 < argc) rec_dir = argv[++i];
        else if (!strcmp(argv[i], "--shot") && i + 1 < argc) shot = argv[++i];
        else if (!strcmp(argv[i], "--version")) { printf("em3d_studio %s\n", em3d_git_hash()); return 0; }
    }
    glfwSetErrorCallback(glfw_err_cb);
    if (!glfwInit()) { fprintf(stderr, "em3d_studio: glfwInit failed (no display?)\n"); return 1; }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif
    GLFWwindow *win = glfwCreateWindow(g_w, g_h, "EM3D × NR-PHY — 三维电磁射线追踪与 5G 融合基带全链路一体机", nullptr, nullptr);
    if (!win) { fprintf(stderr, "em3d_studio: OpenGL 3.3 core context unavailable\n"); glfwTerminate(); return 1; }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    g_hw = (HWND)win;
    gl_set_loader(glfw_loader);
    if (gl_load() != 0) { fprintf(stderr, "em3d_studio: OpenGL 3.3 初始化失败, 请检查显卡驱动\n"); return 1; }
    gpu_compute_init();
    if (render_init() != 0) { fprintf(stderr, "em3d_studio: render_init failed\n"); return 1; }

    studio_init_imgui_fonts();
    ImGui_ImplGlfw_InitForOpenGL(win, true);
#ifdef __APPLE__
    ImGui_ImplOpenGL3_Init("#version 150");
#else
    ImGui_ImplOpenGL3_Init("#version 330");
#endif
    studio_init_state();
    regen_scene(false);
    if (anim_id) {   /* 无头录制: 选中动画 → 运行 → 打开时间轴 → 逐帧录制 */
        const AnimDef *d = anim_find(anim_id);
        int idx = -1;
        for (int i = 0; d && i < anim_count(); i++) if (anim_get(i) == d) idx = i;
        if (idx < 0) { fprintf(stderr, "em3d_studio: unknown animation %s\n", anim_id); return 2; }
        g_anim.args.seed = anim_seed; g_anim.args_def = -1;
        if (!anim_gui_run(idx)) { fprintf(stderr, "em3d_studio: %s\n", g_anim.msg); return 1; }
        if (rec_dir) {
            snprintf(g_anim.rec_dir, sizeof g_anim.rec_dir, "%s", rec_dir);
            CreateDirectoryA(g_anim.rec_dir, NULL);
            g_anim.rec = 1; g_anim.rec_n = 0; g_anim.rec_exit = 1;
        }
    }

    const double t0 = mono_seconds();
    int frame = 0, rc = 0;
    while (g_running && !glfwWindowShouldClose(win)) {
        glfwPollEvents();
        GuiMsg q[64];
        int n;
        while ((n = gui_port_take_messages(q, 64)) > 0)
            for (int i = 0; i < n; i++) on_app_message(q[i].msg, q[i].wp);
        glfwGetFramebufferSize(win, &g_w, &g_h);
        if (g_w <= 0 || g_h <= 0) { glfwWaitEventsTimeout(0.05); continue; }
        g_time = (float)(mono_seconds() - t0);

        update_ui_scale();
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        studio_frame_body();
        frame++;
        if (g_anim.rec_exit == 2) {
            printf("[anim] recorded %ld frames of %s to %s (hash %016llx)\n", g_anim.rec_n, anim_get(g_anim.def)->id, g_anim.rec_dir,
                   (unsigned long long)anim_bus_hash(g_anim.bus));
            rc = g_anim.rec_n == g_anim.tl.n ? 0 : 4;
            break;
        }
        if (g_anim.rec_exit == 1 && !g_anim.rec) { fprintf(stderr, "em3d_studio: %s\n", g_anim.msg); rc = 4; break; }
        if (smoke && frame >= smoke) {
            double cov = write_ppm_shot(shot, g_w, g_h);
            printf("[smoke] %d frames %dx%d, UI coverage %.1f%%, GL %s\n", frame, g_w, g_h, cov * 100.0, (const char *)glGetString(0x1F02));
            rc = cov > 0.02 ? 0 : 3;
            break;
        }
        glfwSwapBuffers(win);
    }
    studio_shutdown_common(ImGui_ImplGlfw_Shutdown);
    glfwDestroyWindow(win);
    glfwTerminate();
    return rc;
}
