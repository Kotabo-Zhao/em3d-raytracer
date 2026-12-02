/* map_editor.hpp — 内置交互式 2D/3D 地图编辑器 (工作区 ⑤)
 * 支持: 蓝图点选放置/拖拽移动/属性精调/材质实时切换/撤销/预设模板/导入当前场景/JSON存读/一键同步3D仿真
 */
#ifndef EM3D_MAP_EDITOR_HPP
#define EM3D_MAP_EDITOR_HPP

#include <vector>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>

enum MapObjType {
    MAP_OBJ_BOX = 0,        /* 矩形建筑 */
    MAP_OBJ_SETBACK = 1,    /* 退台地标塔楼 */
    MAP_OBJ_PITCHED = 2,    /* 坡屋顶建筑 */
    MAP_OBJ_POLY = 3,       /* 异形多边形塔楼 (3..12边) */
    MAP_OBJ_CYLINDER = 4,   /* 圆柱玻璃塔 */
    MAP_OBJ_TREE = 5,       /* 行道树/植物 (M_FOLIAGE) */
    MAP_OBJ_LAMP = 6,       /* 发光路灯 (M_METAL+M_LAMP) */
    MAP_OBJ_HUMAN = 7       /* 行人障碍物 (M_HUMAN) */
};

struct MapObj {
    int   type;
    float cx, cy;    /* 中心坐标 (m) */
    float w, d;      /* 宽/长 (矩形类) 或 2*r (圆/多边形) */
    float h;         /* 高度 (m) */
    int   sides;     /* 多边形边数 (3..12) */
    int   mat;       /* 材质索引 0..MAT3_COUNT-1 */
};

static std::vector<MapObj> g_ed_objs;
static std::vector<std::vector<MapObj>> g_ed_undo;
static int   g_ed_sel        = -1;   /* 当前选中物体索引 */
static int   g_ed_tool       = 0;    /* 0=选择/拖拽, 1..8 对应 MAP_OBJ_* 放置画笔 */
static int   g_ed_def_mat    = M_CONCRETE;
static float g_ed_def_w      = 16.0f;
static float g_ed_def_d      = 14.0f;
static float g_ed_def_h      = 22.0f;
static int   g_ed_def_sides  = 6;
static int   g_ed_drag_mode  = 0;    /* 0=无, 1=拖物体, 2=拖TX, 3=拖RX */
static bool  g_ed_inited     = false;
static char  g_ed_msg[128]   = "";

static void ed_push_undo() {
    if (g_ed_undo.size() >= 24) g_ed_undo.erase(g_ed_undo.begin());
    g_ed_undo.push_back(g_ed_objs);
}

static void ed_import_from_scene() {
    ed_push_undo();
    g_ed_objs.clear();
    for (int i = 0; i < g_sc.nbld; i++) {
        const Bld3 &b = g_sc.bld[i];
        MapObj o = {};
        o.type = MAP_OBJ_BOX;
        o.cx = 0.5f * (b.x0 + b.x1);
        o.cy = 0.5f * (b.y0 + b.y1);
        o.w  = std::max(2.0f, b.x1 - b.x0);
        o.d  = std::max(2.0f, b.y1 - b.y0);
        o.h  = std::max(2.0f, b.h);
        o.sides = 6;
        o.mat = (b.mat >= 0 && b.mat < MAT3_COUNT) ? b.mat : M_CONCRETE;
        g_ed_objs.push_back(o);
    }
    g_ed_sel = g_ed_objs.empty() ? -1 : 0;
    snprintf(g_ed_msg, sizeof(g_ed_msg), "已导入当前 3D 场景中的 %d 栋建筑到编辑器", (int)g_ed_objs.size());
}

static void ed_apply_to_scene(bool run_sim_now = true) {
    scene_reset_empty(&g_sc, g_sc.size, M_ASPHALT);
    for (const auto &o : g_ed_objs) {
        if (o.type == MAP_OBJ_BOX || o.type == MAP_OBJ_SETBACK || o.type == MAP_OBJ_PITCHED) {
            scene_add_box_building(&g_sc, o.cx - o.w * 0.5f, o.cy - o.d * 0.5f,
                                   o.cx + o.w * 0.5f, o.cy + o.d * 0.5f, o.h, o.mat, o.type);
        } else if (o.type == MAP_OBJ_POLY) {
            scene_add_poly_building(&g_sc, o.cx, o.cy, std::max(1.5f, o.w * 0.5f), o.h, o.sides, o.mat);
        } else if (o.type == MAP_OBJ_CYLINDER) {
            scene_add_cylinder(&g_sc, o.cx, o.cy, std::max(1.5f, o.w * 0.5f), o.h, 20, o.mat);
        } else if (o.type == MAP_OBJ_TREE) {
            scene_add_tree(&g_sc, o.cx, o.cy, clampf(o.h / 6.0f, 0.5f, 2.5f));
        } else if (o.type == MAP_OBJ_LAMP) {
            scene_add_streetlight(&g_sc, o.cx, o.cy, clampf(o.h, 3.0f, 12.0f), 1.0f, 0.0f);
        } else if (o.type == MAP_OBJ_HUMAN) {
            scene_add_human(&g_sc, o.cx, o.cy, 0.0f);
        }
    }
    render_upload(&g_sc);
    if (run_sim_now) {
        run_probe_at(g_has_probe ? g_probe.rx : g_rb);
        start_sim();
    }
    snprintf(g_ed_msg, sizeof(g_ed_msg), "已同步 %d 个物体到 3D 场景并重建 SAH-BVH 与射线追踪！", (int)g_ed_objs.size());
}

static void ed_load_preset(int pid) {
    ed_push_undo();
    g_ed_objs.clear();
    float S0 = g_sc.size;
    float c = S0 * 0.5f;
    if (pid == 1) { /* 双楼峡谷 (测试绕射与多径反射) */
        g_ed_objs.push_back({ MAP_OBJ_SETBACK, c, c - 18.0f, 36.0f, 14.0f, 28.0f, 6, M_CONCRETE });
        g_ed_objs.push_back({ MAP_OBJ_POLY,    c, c + 20.0f, 22.0f, 22.0f, 34.0f, 8, M_GLASS });
        g_ed_objs.push_back({ MAP_OBJ_TREE,    c - 22.0f, c + 2.0f, 4.0f, 4.0f, 6.5f, 6, M_FOLIAGE });
        g_ed_objs.push_back({ MAP_OBJ_LAMP,    c + 22.0f, c + 2.0f, 2.0f, 2.0f, 6.2f, 4, M_METAL });
        g_ed_objs.push_back({ MAP_OBJ_HUMAN,   c + 6.0f,  c + 2.0f, 1.5f, 1.5f, 1.75f, 4, M_HUMAN });
        g_cfg.tx = v3(c - 45.0f, c, 12.0f);
        g_rb     = v3(c + 45.0f, c, 1.5f);
    } else if (pid == 2) { /* 十字路口 NLOS 拐弯 */
        g_ed_objs.push_back({ MAP_OBJ_SETBACK, c - 26.0f, c - 26.0f, 30.0f, 30.0f, 30.0f, 6, M_CONCRETE });
        g_ed_objs.push_back({ MAP_OBJ_PITCHED, c + 26.0f, c - 26.0f, 28.0f, 28.0f, 18.0f, 6, M_BRICK });
        g_ed_objs.push_back({ MAP_OBJ_POLY,    c - 26.0f, c + 26.0f, 26.0f, 26.0f, 36.0f, 6, M_GLASS });
        g_ed_objs.push_back({ MAP_OBJ_BOX,     c + 26.0f, c + 26.0f, 30.0f, 30.0f, 26.0f, 6, M_METAL });
        g_ed_objs.push_back({ MAP_OBJ_LAMP,    c - 8.0f,  c - 8.0f,  2.0f,  2.0f,  6.2f, 4, M_METAL });
        g_ed_objs.push_back({ MAP_OBJ_LAMP,    c + 8.0f,  c + 8.0f,  2.0f,  2.0f,  6.2f, 4, M_METAL });
        g_ed_objs.push_back({ MAP_OBJ_TREE,    c + 9.0f,  c - 9.0f,  4.0f,  4.0f,  6.0f, 6, M_FOLIAGE });
        g_ed_objs.push_back({ MAP_OBJ_HUMAN,   c + 2.0f,  c + 18.0f, 1.5f,  1.5f,  1.75f, 4, M_HUMAN });
        g_cfg.tx = v3(c - 52.0f, c, 14.0f);
        g_rb     = v3(c, c + 46.0f, 1.5f);
    } else if (pid == 3) { /* 森林公园 (植被衰减 + 人体遮挡) */
        for (int i = -2; i <= 2; i++) {
            for (int j = -1; j <= 1; j++) {
                g_ed_objs.push_back({ MAP_OBJ_TREE, c + i * 16.0f, c + j * 14.0f, 4.5f, 4.5f, 6.8f, 6, M_FOLIAGE });
            }
        }
        g_ed_objs.push_back({ MAP_OBJ_HUMAN, c - 4.0f, c + 3.0f, 1.5f, 1.5f, 1.75f, 4, M_HUMAN });
        g_ed_objs.push_back({ MAP_OBJ_HUMAN, c + 8.0f, c - 3.0f, 1.5f, 1.5f, 1.75f, 4, M_HUMAN });
        g_ed_objs.push_back({ MAP_OBJ_LAMP,  c, c + 24.0f, 2.0f, 2.0f, 6.0f, 4, M_METAL });
        g_cfg.tx = v3(c - 48.0f, c, 8.0f);
        g_rb     = v3(c + 48.0f, c, 1.5f);
    }
    g_ed_sel = g_ed_objs.empty() ? -1 : 0;
    ed_apply_to_scene(true);
}

static void ed_save_map_json() {
    FILE *fp = fopen("em3d_custom_map.json", "w");
    if (!fp) { snprintf(g_ed_msg, sizeof(g_ed_msg), "保存地图失败"); return; }
    fprintf(fp, "{\n  \"size\": %.2f,\n  \"objects\": [\n", g_sc.size);
    for (size_t i = 0; i < g_ed_objs.size(); i++) {
        const auto &o = g_ed_objs[i];
        fprintf(fp, "    {\"type\":%d,\"cx\":%.2f,\"cy\":%.2f,\"w\":%.2f,\"d\":%.2f,\"h\":%.2f,\"sides\":%d,\"mat\":%d}%s\n",
                o.type, o.cx, o.cy, o.w, o.d, o.h, o.sides, o.mat, (i + 1 < g_ed_objs.size()) ? "," : "");
    }
    fprintf(fp, "  ]\n}\n");
    fclose(fp);
    snprintf(g_ed_msg, sizeof(g_ed_msg), "已保存自定义地图至 em3d_custom_map.json (%d 个物体)", (int)g_ed_objs.size());
}

static void ed_load_map_json() {
    FILE *fp = fopen("em3d_custom_map.json", "r");
    if (!fp) { snprintf(g_ed_msg, sizeof(g_ed_msg), "未找到 em3d_custom_map.json"); return; }
    ed_push_undo();
    g_ed_objs.clear();
    char line[256];
    while (fgets(line, sizeof(line), fp)) {
        MapObj o = {};
        if (sscanf(line, " {\"type\":%d,\"cx\":%f,\"cy\":%f,\"w\":%f,\"d\":%f,\"h\":%f,\"sides\":%d,\"mat\":%d}",
                   &o.type, &o.cx, &o.cy, &o.w, &o.d, &o.h, &o.sides, &o.mat) == 8) {
            g_ed_objs.push_back(o);
        }
    }
    fclose(fp);
    g_ed_sel = g_ed_objs.empty() ? -1 : 0;
    ed_apply_to_scene(true);
    snprintf(g_ed_msg, sizeof(g_ed_msg), "已加载 em3d_custom_map.json (%d 个物体)", (int)g_ed_objs.size());
}

static void draw_map_editor_workspace() {
    if (!g_ed_inited) {
        ed_import_from_scene();
        g_ed_inited = true;
    }
    float avail_w = ImGui::GetContentRegionAvail().x;
    float avail_h = ImGui::GetContentRegionAvail().y;
    float left_w  = clampf(avail_w * 0.64f, S(340.0f), std::max(S(340.0f), avail_w - S(270.0f)));

    /* 左栏 (64%): 交互式 2D 俯视蓝图画布 */
    ImGui::BeginChild("##MapEdCanvas", ImVec2(left_w, avail_h), true, ImGuiWindowFlags_NoScrollbar);
    {
        ImGui::TextColored(ImVec4(0.32f, 0.90f, 1.0f, 1.0f),
            "2D 俯视地图编辑器 (网格=%.0fm×%.0fm | 物体=%d) — 左键%s，可直接拖拽 TX(橙) / RX(青)",
            g_sc.size, g_sc.size, (int)g_ed_objs.size(), g_ed_tool == 0 ? "选择并拖拽物体" : "点击画布任意位置投放");
        if (g_ed_msg[0]) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.58f, 1.0f), " | %s", g_ed_msg);
        }

        ImVec2 c0 = ImGui::GetCursorScreenPos();
        ImVec2 cav = ImGui::GetContentRegionAvail();
        float side = std::max(S(240.0f), std::min(cav.x - S(8.0f), cav.y - S(8.0f)));
        ImVec2 p0(c0.x + (cav.x - side) * 0.5f, c0.y + (cav.y - side) * 0.5f);
        ImVec2 p1(p0.x + side, p0.y + side);
        ImDrawList *dl = ImGui::GetWindowDrawList();

        dl->AddRectFilled(p0, p1, IM_COL32(10, 16, 28, 250), S(6.0f));
        dl->AddRect(p0, p1, IM_COL32(55, 92, 140, 230), S(6.0f), 0, 1.5f);

        auto w2s = [&](float wx, float wy) -> ImVec2 {
            return ImVec2(p0.x + (wx / g_sc.size) * side, p1.y - (wy / g_sc.size) * side);
        };
        auto s2w = [&](ImVec2 sp) -> V3 {
            float wx = clampf((sp.x - p0.x) / side * g_sc.size, 2.0f, g_sc.size - 2.0f);
            float wy = clampf((p1.y - sp.y) / side * g_sc.size, 2.0f, g_sc.size - 2.0f);
            return v3(wx, wy, 0.0f);
        };

        /* 坐标网格 (10x10) */
        for (int i = 1; i < 10; i++) {
            float t = (float)i / 10.0f;
            dl->AddLine(ImVec2(p0.x + t * side, p0.y), ImVec2(p0.x + t * side, p1.y), IM_COL32(36, 54, 82, 130));
            dl->AddLine(ImVec2(p0.x, p0.y + t * side), ImVec2(p1.x, p0.y + t * side), IM_COL32(36, 54, 82, 130));
        }

        /* 绘制所有地图物体 */
        for (int i = 0; i < (int)g_ed_objs.size(); i++) {
            const MapObj &o = g_ed_objs[i];
            const Mat3 &m = MAT3[(o.mat >= 0 && o.mat < MAT3_COUNT) ? o.mat : 0];
            ImU32 fill = IM_COL32((int)(m.r * 220), (int)(m.g * 220), (int)(m.b * 220), 195);
            ImU32 bord = (i == g_ed_sel) ? IM_COL32(255, 225, 65, 255) : IM_COL32(200, 220, 245, 160);
            float th = (i == g_ed_sel) ? 2.6f : 1.1f;
            ImVec2 c = w2s(o.cx, o.cy);

            if (o.type == MAP_OBJ_TREE) {
                float r = std::max(S(5.0f), (o.w * 0.5f / g_sc.size) * side);
                dl->AddCircleFilled(c, r, IM_COL32(38, 165, 68, 220));
                dl->AddCircle(c, r, bord, 16, th);
            } else if (o.type == MAP_OBJ_LAMP) {
                dl->AddCircleFilled(c, S(4.5f), IM_COL32(255, 215, 75, 245));
                dl->AddCircle(c, S(7.0f), bord, 12, th);
            } else if (o.type == MAP_OBJ_HUMAN) {
                dl->AddCircleFilled(c, S(4.5f), IM_COL32(85, 165, 255, 240));
                dl->AddCircle(c, S(4.5f), bord, 12, th);
            } else if (o.type == MAP_OBJ_POLY || o.type == MAP_OBJ_CYLINDER) {
                float r = std::max(S(6.0f), (o.w * 0.5f / g_sc.size) * side);
                int seg = (o.type == MAP_OBJ_CYLINDER) ? 20 : std::max(3, o.sides);
                dl->AddCircleFilled(c, r, fill, seg);
                dl->AddCircle(c, r, bord, seg, th);
            } else {
                ImVec2 a = w2s(o.cx - o.w * 0.5f, o.cy + o.d * 0.5f);
                ImVec2 b = w2s(o.cx + o.w * 0.5f, o.cy - o.d * 0.5f);
                dl->AddRectFilled(a, b, fill, S(2.0f));
                dl->AddRect(a, b, bord, S(2.0f), 0, th);
                if (o.type == MAP_OBJ_SETBACK) {
                    dl->AddRect(ImVec2(a.x + (b.x - a.x) * 0.22f, a.y + (b.y - a.y) * 0.22f),
                                ImVec2(b.x - (b.x - a.x) * 0.22f, b.y - (b.y - a.y) * 0.22f), IM_COL32(255, 255, 255, 120));
                } else if (o.type == MAP_OBJ_PITCHED) {
                    dl->AddLine(a, b, IM_COL32(255, 230, 190, 140));
                    dl->AddLine(ImVec2(b.x, a.y), ImVec2(a.x, b.y), IM_COL32(255, 230, 190, 140));
                }
            }
        }

        /* 绘制 TX & RX 位置与连线 */
        ImVec2 txp = w2s(g_cfg.tx.x, g_cfg.tx.y);
        V3 rxv = g_has_probe ? g_probe.rx : g_rb;
        ImVec2 rxp = w2s(rxv.x, rxv.y);
        dl->AddLine(txp, rxp, IM_COL32(56, 220, 248, 110), 1.4f);
        dl->AddCircleFilled(txp, S(7.5f), IM_COL32(251, 146, 60, 255));
        dl->AddText(ImVec2(txp.x + S(9), txp.y - S(8)), IM_COL32(255, 190, 110, 255), "TX");
        dl->AddCircleFilled(rxp, S(7.5f), IM_COL32(34, 211, 238, 255));
        dl->AddText(ImVec2(rxp.x + S(9), rxp.y - S(8)), IM_COL32(110, 240, 255, 255), "RX");

        /* 鼠标交互处理 */
        ImGui::SetCursorScreenPos(p0);
        ImGui::InvisibleButton("##EdCanvasHit", ImVec2(side, side));
        ImVec2 mp = ImGui::GetMousePos();
        if (ImGui::IsItemHovered() && ImGui::IsMouseClicked(0)) {
            if (hypotf(mp.x - txp.x, mp.y - txp.y) < S(12.0f)) {
                g_ed_drag_mode = 2;
            } else if (hypotf(mp.x - rxp.x, mp.y - rxp.y) < S(12.0f)) {
                g_ed_drag_mode = 3;
            } else if (g_ed_tool == 0) {
                V3 wp = s2w(mp);
                g_ed_sel = -1;
                for (int i = (int)g_ed_objs.size() - 1; i >= 0; i--) {
                    const MapObj &o = g_ed_objs[i];
                    float hw = std::max(3.5f, o.w * 0.5f), hd = std::max(3.5f, o.d * 0.5f);
                    if (fabsf(wp.x - o.cx) <= hw && fabsf(wp.y - o.cy) <= hd) {
                        g_ed_sel = i; g_ed_drag_mode = 1; ed_push_undo(); break;
                    }
                }
            } else {
                V3 wp = s2w(mp);
                ed_push_undo();
                MapObj o = {};
                o.type = g_ed_tool - 1;
                o.cx = wp.x; o.cy = wp.y;
                o.w = (o.type >= MAP_OBJ_TREE) ? 4.0f : g_ed_def_w;
                o.d = (o.type >= MAP_OBJ_TREE) ? 4.0f : g_ed_def_d;
                o.h = (o.type == MAP_OBJ_TREE) ? 6.5f : (o.type == MAP_OBJ_LAMP ? 6.2f : (o.type == MAP_OBJ_HUMAN ? 1.75f : g_ed_def_h));
                o.sides = g_ed_def_sides;
                o.mat = (o.type == MAP_OBJ_TREE) ? M_FOLIAGE : (o.type == MAP_OBJ_LAMP ? M_METAL : (o.type == MAP_OBJ_HUMAN ? M_HUMAN : g_ed_def_mat));
                g_ed_objs.push_back(o);
                g_ed_sel = (int)g_ed_objs.size() - 1;
                ed_apply_to_scene(false);
            }
        }
        if (ImGui::IsMouseDown(0) && g_ed_drag_mode > 0) {
            V3 wp = s2w(mp);
            if (g_ed_drag_mode == 1 && g_ed_sel >= 0 && g_ed_sel < (int)g_ed_objs.size()) {
                g_ed_objs[g_ed_sel].cx = wp.x; g_ed_objs[g_ed_sel].cy = wp.y;
            } else if (g_ed_drag_mode == 2) {
                g_cfg.tx.x = wp.x; g_cfg.tx.y = wp.y;
            } else if (g_ed_drag_mode == 3) {
                g_rb.x = wp.x; g_rb.y = wp.y;
            }
        }
        if (ImGui::IsMouseReleased(0) && g_ed_drag_mode > 0) {
            int dm = g_ed_drag_mode;
            g_ed_drag_mode = 0;
            if (dm == 1) ed_apply_to_scene(false);
            else { run_probe_at(g_rb); start_sim(); }
        }
    }
    ImGui::EndChild();

    ImGui::SameLine();

    /* 右栏 (36%): 工具画笔 + 选中物体属性精调 + 预设/存取 + 同步 3D */
    ImGui::BeginChild("##MapEdInspector", ImVec2(-1, avail_h), true);
    {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.60f, 0.42f, 1.0f));
        if (ImGui::Button("✓ 应用地图并运行 3D 电磁仿真 →", ImVec2(-1, ImGui::GetFrameHeight() + S(6.0f)))) {
            ed_apply_to_scene(true);
            g_active_workspace = 0;
        }
        ImGui::PopStyleColor();
        ImGui::Separator();

        ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "【1. 画笔工具选择】");
        const char *tools[9] = {
            "选择/拖拽", "放矩形楼", "放退台塔",
            "放坡屋顶",  "放多边楼", "放圆柱塔",
            "放行道树",  "放发光路灯", "放行人"
        };
        ImGui::Columns(3, "##edtool3", false);
        for (int t = 0; t < 9; t++) {
            bool on = (g_ed_tool == t);
            ImGui::PushStyleColor(ImGuiCol_Button, on ? ImVec4(0.08f, 0.56f, 0.78f, 1.0f) : ImVec4(0.16f, 0.22f, 0.34f, 1.0f));
            if (ImGui::Button(tools[t], ImVec2(-1, 0))) g_ed_tool = t;
            ImGui::PopStyleColor();
            ImGui::NextColumn();
        }
        ImGui::Columns(1);
        ImGui::Separator();

        /* 选中物体属性精调 */
        if (g_ed_sel >= 0 && g_ed_sel < (int)g_ed_objs.size()) {
            MapObj &o = g_ed_objs[g_ed_sel];
            ImGui::TextColored(ImVec4(0.98f, 0.82f, 0.35f, 1.0f), "【2. 选中物体 #%d 属性精调】", g_ed_sel);
            bool ch = false;
            ch |= ImGui::SliderFloat("中心 X (m)", &o.cx, 2.0f, g_sc.size - 2.0f, "%.1f");
            ch |= ImGui::SliderFloat("中心 Y (m)", &o.cy, 2.0f, g_sc.size - 2.0f, "%.1f");
            if (o.type < MAP_OBJ_TREE) {
                ch |= ImGui::SliderFloat("宽/直径 W (m)", &o.w, 3.0f, 60.0f, "%.1f");
                if (o.type <= MAP_OBJ_PITCHED) ch |= ImGui::SliderFloat("进深 D (m)", &o.d, 3.0f, 60.0f, "%.1f");
                ch |= ImGui::SliderFloat("建筑高度 H (m)", &o.h, 3.0f, 60.0f, "%.1f");
                if (o.type == MAP_OBJ_POLY) ch |= ImGui::SliderInt("多边形边数", &o.sides, 3, 12);
                const char *mn[11];
                for (int m = 0; m < MAT3_COUNT && m < 11; m++) mn[m] = MAT3[m].name;
                ch |= ImGui::Combo("电磁材质", &o.mat, mn, std::min(MAT3_COUNT, 11));
                const Mat3 &mm = MAT3[(o.mat >= 0 && o.mat < MAT3_COUNT) ? o.mat : 0];
                ImGui::TextDisabled("介电参数: ε_r = %.2f | σ = %.3f S/m | 厚 = %.2f m", mm.er, mm.sigma, mm.thickness);
            } else {
                ch |= ImGui::SliderFloat("高度 H (m)", &o.h, 1.5f, 14.0f, "%.2f");
            }
            if (ch) ed_apply_to_scene(false);

            ImGui::Columns(2, "##selact2", false);
            if (ImGui::Button("复制物体", ImVec2(-1, 0))) {
                ed_push_undo();
                MapObj cp = o; cp.cx = std::min(g_sc.size - 4.0f, cp.cx + 8.0f);
                g_ed_objs.push_back(cp); g_ed_sel = (int)g_ed_objs.size() - 1;
                ed_apply_to_scene(false);
            }
            ImGui::NextColumn();
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.76f, 0.22f, 0.22f, 1.0f));
            if (ImGui::Button("删除选中", ImVec2(-1, 0))) {
                ed_push_undo();
                g_ed_objs.erase(g_ed_objs.begin() + g_ed_sel);
                g_ed_sel = g_ed_objs.empty() ? -1 : std::min(g_ed_sel, (int)g_ed_objs.size() - 1);
                ed_apply_to_scene(false);
            }
            ImGui::PopStyleColor();
            ImGui::Columns(1);
        } else {
            ImGui::TextDisabled("在左侧点击任意物体进行属性精调，或选画笔点击投放新物体。");
        }

        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "【3. 场景操作与经典实验地图模板】");
        ImGui::Columns(2, "##edops2", false);
        if (ImGui::Button("导入当前3D场景", ImVec2(-1, 0))) ed_import_from_scene();
        ImGui::NextColumn();
        if (ImGui::Button("清空为空白地图", ImVec2(-1, 0))) { ed_push_undo(); g_ed_objs.clear(); g_ed_sel = -1; ed_apply_to_scene(false); }
        ImGui::NextColumn();
        if (ImGui::Button("撤销上一步", ImVec2(-1, 0)) && !g_ed_undo.empty()) { g_ed_objs = g_ed_undo.back(); g_ed_undo.pop_back(); g_ed_sel = -1; ed_apply_to_scene(false); }
        ImGui::NextColumn();
        if (ImGui::Button("保存地图JSON", ImVec2(-1, 0))) ed_save_map_json();
        ImGui::NextColumn();
        if (ImGui::Button("加载地图JSON", ImVec2(-1, 0))) ed_load_map_json();
        ImGui::NextColumn();
        if (ImGui::Button("模板: 双楼峡谷", ImVec2(-1, 0))) ed_load_preset(1);
        ImGui::NextColumn();
        if (ImGui::Button("模板: 十字路口", ImVec2(-1, 0))) ed_load_preset(2);
        ImGui::NextColumn();
        if (ImGui::Button("模板: 森林公园", ImVec2(-1, 0))) ed_load_preset(3);
        ImGui::Columns(1);
    }
    ImGui::EndChild();
}

#endif /* EM3D_MAP_EDITOR_HPP */
