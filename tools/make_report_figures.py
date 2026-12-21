# -*- coding: utf-8 -*-
"""Generate figures for the routeopt discussion-class report using Pillow only.
Usage: python tools/make_report_figures.py   (from project root)
"""
import math
import os
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "deliverables", "report_assets")
os.makedirs(OUT, exist_ok=True)
FD = r"C:\Windows\Fonts"

NAVY = "#0F2A43"; INK = "#1E293B"; SLATE = "#334155"; MUTED = "#64748B"; GRID = "#E2E8F0"
BG = "#F8FAFC"; WHITE = "#FFFFFF"; BLUE = "#2563EB"; BLUE_L = "#EFF6FF"; BLUE_B = "#BFDBFE"
TEAL = "#0D9488"; TEAL_L = "#ECFDF5"; TEAL_B = "#99F6E4"; AMBER = "#D97706"; AMBER_L = "#FFFBEB"; AMBER_B = "#FDE68A"
PURPLE = "#7C3AED"; PURPLE_L = "#F5F3FF"; PURPLE_B = "#DDD6FE"; ROSE = "#E11D48"; ROSE_L = "#FFF1F2"; ROSE_B = "#FECDD3"
RED = "#DC2626"; GREEN = "#059669"; CYAN = "#0891B2"


def font(size, bold=False, mono=False):
    if mono:
        name = "consolab.ttf" if bold else "consola.ttf"
    else:
        name = "msyhbd.ttc" if bold else "msyh.ttc"
    return ImageFont.truetype(os.path.join(FD, name), size=size)


def center_text(draw, box, text, f, fill, spacing=6, align="center"):
    x0, y0, x1, y1 = box
    lines = text.split("\n")
    bb_all = draw.multiline_textbbox((0, 0), text, font=f, spacing=spacing, align=align)
    tw, th = bb_all[2] - bb_all[0], bb_all[3] - bb_all[1]
    x = x0 + (x1 - x0 - tw) / 2 - bb_all[0]
    y = y0 + (y1 - y0 - th) / 2 - bb_all[1]
    draw.multiline_text((x, y), text, font=f, fill=fill, spacing=spacing, align=align)


def shadow_card(draw, box, fill, outline, radius=22, width=3, shadow=True):
    x0, y0, x1, y1 = box
    if shadow:
        draw.rounded_rectangle((x0 + 5, y0 + 7, x1 + 5, y1 + 7), radius=radius, fill="#E2E8F0")
    draw.rounded_rectangle(box, radius=radius, fill=fill, outline=outline, width=width)


def arrow(draw, start, end, color=MUTED, width=5, head=15):
    x0, y0 = start; x1, y1 = end
    draw.line([start, end], fill=color, width=width)
    ang = math.atan2(y1 - y0, x1 - x0)
    for da in (2.68, -2.68):
        draw.line([end, (x1 + head * math.cos(ang + da), y1 + head * math.sin(ang + da))], fill=color, width=width)


def header(draw, title, subtitle, W):
    draw.text((68, 38), title, font=font(46, True), fill=NAVY)
    draw.text((70, 104), subtitle, font=font(25), fill=MUTED)


def make_architecture():
    W, H = 1700, 1040
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    header(d, "routeopt 总体架构：从抽象图类到物流路径优化应用", "C++17 模板 · header-only 数据结构 · CMake/Ninja · 零第三方依赖", W)

    # CLI layer
    shadow_card(d, (90, 165, 1610, 290), NAVY, NAVY, radius=24)
    center_text(d, (90, 176, 1610, 228), "CLI 命令层   src/main.cpp", font(35, True), WHITE)
    center_text(d, (90, 228, 1610, 280), "info  ·  tsp --algo dp|brute|nn|2opt  ·  vrp  ·  cycle", font(26, False, True), "#CBD5E1")

    # Application layer
    shadow_card(d, (90, 360, 1610, 645), TEAL_L, TEAL_B, radius=24, width=3)
    d.text((122, 378), "应用层   include/route/*", font=font(33, True), fill="#065F46")
    apps = [
        ("instance.hpp", "TSPLIB 风格解析\nEUC_2D 距离矩阵\nbuild_graph → 完全图"),
        ("tsp.hpp", "Held–Karp 精确 DP\n全排列 · 最近邻\n2-opt 局部搜索"),
        ("vrp.hpp", "Clarke–Wright 节约法\n逐路线 2-opt\nvalidate_vrp 独立校验"),
    ]
    x = 122
    colors = [(BLUE, BLUE_L, BLUE_B), (AMBER, AMBER_L, AMBER_B), (PURPLE, PURPLE_L, PURPLE_B)]
    for (title, desc), (col, light, border) in zip(apps, colors):
        shadow_card(d, (x, 436, x + 468, 618), WHITE, border, radius=18, width=2, shadow=False)
        d.text((x + 24, 448), title, font=font(29, True, True), fill=col)
        center_text(d, (x + 20, 490, x + 448, 606), desc, font(24), SLATE, spacing=6)
        x += 493

    # Graph layer
    shadow_card(d, (90, 700, 1610, 976), BLUE_L, BLUE_B, radius=24, width=3)
    d.text((122, 716), "图抽象与邻接数组实现   include/*.h", font=font(33, True), fill="#1E3A8A")
    gcards = [
        ("graph<T>", "教材程序 16-1 抽象类\n12 个纯虚函数 + bfs/dfs/connected\n新增公有 cycle() 判环"),
        ("arrayWGraph<T> : graph<T>", "adj[v]：按 to 升序的 vector<Arc>\nArc{to,w}；空间 O(n+e)\n二分查边 · 动态插删"),
        ("arrayGraph : arrayWGraph<bool>", "无权无向图：布尔权表示有边\nweighted() = false\n复用全部接口与 cycle()"),
    ]
    x = 122
    gcol = [(NAVY, "DCE8F5"), (BLUE, BLUE_L), (CYAN, TEAL_L)]
    for (title, desc), (col, light) in zip(gcards, gcol):
        shadow_card(d, (x, 775, x + 468, 946), WHITE, col, radius=18, width=2, shadow=False)
        title_size = 23 if title.startswith("arrayGraph") else 27
        d.text((x + 22, 784), title, font=font(title_size, True, True if "array" in title else False), fill=col)
        center_text(d, (x + 16, 825, x + 452, 938), desc, font(23), SLATE, spacing=5)
        x += 493

    # arrows
    arrow(d, (510, 290), (510, 358), color=TEAL, width=6, head=15)
    arrow(d, (1300, 290), (1300, 358), color=TEAL, width=6, head=15)
    d.text((528, 307), "调用应用算法", font=font(22), fill=SLATE)
    arrow(d, (520, 645), (520, 698), color=BLUE, width=6, head=15)
    arrow(d, (1410, 645), (1410, 698), color=BLUE, width=6, head=15)
    d.text((540, 656), "TSP / CVRP 的距离图 = arrayWGraph<long long>", font=font(22), fill=SLATE)
    d.text((1432, 656), "cycle 命令", font=font(22), fill=SLATE)
    img.save(os.path.join(OUT, "architecture.png"))


def make_cycle_diagram():
    W, H = 1600, 950
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    header(d, "无向图判环：graph::cycle() 的迭代 DFS", "示例 instances/cycle_example.txt：6 个顶点、6 条无向边（简单图）", W)
    pos = {1: (250, 430), 2: (560, 205), 3: (900, 410), 4: (610, 650), 5: (980, 690), 6: (1290, 690)}
    R = 50
    # edges: cycle tree edges blue, back edge red, tail teal
    def edge(a, b, color, width=7, dash=False):
        x1, y1 = pos[a]; x2, y2 = pos[b]
        dx, dy = x2 - x1, y2 - y1; dist = math.hypot(dx, dy)
        ux, uy = dx / dist, dy / dist
        sx, sy = x1 + ux * (R + 5), y1 + uy * (R + 5)
        ex, ey = x2 - ux * (R + 10), y2 - uy * (R + 10)
        if not dash:
            arrow(d, (sx, sy), (ex, ey), color, width, head=17)
        else:
            # double-headed red dashed
            def dashed_line(p1, p2, col, w=7, on=18, off=11):
                L = math.hypot(p2[0]-p1[0], p2[1]-p1[1]); ux=(p2[0]-p1[0])/L; uy=(p2[1]-p1[1])/L
                t=0
                while t < L:
                    e=min(t+on,L)
                    d.line([(p1[0]+ux*t,p1[1]+uy*t),(p1[0]+ux*e,p1[1]+uy*e)], fill=col, width=w)
                    t=e+off
            mx, my = x1 + ux * (R + 8), y1 + uy * (R + 8)
            nx, ny = x2 - ux * (R + 8), y2 - uy * (R + 8)
            dashed_line((mx, my), (nx, ny), color)
            arrow(d, (mx + ux*10, my + uy*10), (mx, my), color, width, head=18)
            arrow(d, (nx - ux*10, ny - uy*10), (nx, ny), color, width, head=18)
    # tree edges with arrows parent -> child
    for a, b, col in [(1, 2, BLUE), (1, 4, BLUE), (4, 3, BLUE), (4, 5, TEAL), (5, 6, TEAL)]:
        edge(a, b, col)
    # non-tree back edge 2--3 detected from 3 scanning 2
    edge(2, 3, RED, width=8, dash=True)

    # nodes
    for v, (x, y) in pos.items():
        d.ellipse((x - R + 5, y - R + 7, x + R + 5, y + R + 7), fill="#CBD5E1")
        fill = RED if v == 3 else (TEAL if v in (5, 6) else BLUE)
        d.ellipse((x - R, y - R, x + R, y + R), fill=fill, outline=WHITE, width=4)
        center_text(d, (x - R, y - R, x + R, y + R), f"v{v}", font(32, True), WHITE)
    # annotations
    labels = {1: ("起点，parent=0", 200, 495), 2: ("parent=1", 510, 270), 4: ("parent=1", 560, 715),
              3: ("parent=4 · 正在扫描", 915, 502), 5: ("parent=4", 930, 755), 6: ("parent=5", 1240, 755)}
    for v, (txt, x, y) in labels.items():
        bb = d.textbbox((0, 0), txt, font=font(23, True if v == 3 else False))
        w = bb[2] - bb[0]
        col = RED if v == 3 else SLATE
        d.text((x + (100 - w) / 2 if False else x + 50 - w / 2, y), txt, font=font(23, True if v == 3 else False), fill=col)

    # legend / inference card at right top
    shadow_card(d, (1040, 190, 1530, 490), WHITE, RED, radius=22, width=3, shadow=False)
    d.text((1070, 210), "在 v3 处发现环", font=font(33, True), fill=RED)
    lines = ["扫描 v3 的邻接点：", "  · v4 已访问且 = parent[3] → 跳过", "  · v2 已访问且 ≠ parent[3] → 发现非树边", "", "生成树路径 v3→v4→v1→v2", "加上边 (v2,v3) 闭合为环：", "v1→v2→v3→v4→v1"]
    y = 270
    for i, ln in enumerate(lines):
        col = RED if i >= 4 else SLATE
        d.text((1070, y), ln, font=font(24, i == 6, False), fill=col)
        y += 30 if ln else 13

    # bottom band
    shadow_card(d, (70, 830, 1530, 920), NAVY, NAVY, radius=20, shadow=False)
    center_text(d, (90, 830, 1510, 920), "判据：访问到已标记且不是父结点的邻点 → 非树边 → 与 DFS 树上唯一路径构成简单环", font(28, True), WHITE)
    img.save(os.path.join(OUT, "cycle_demo.png"))


def make_tsp_routes():
    W, H = 1560, 730
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    header(d, "TSP 示例 demo8：精确最优 vs 最近邻贪心", "EUCL_2D 坐标取整距离 · 顶点 1 为仓库/起点 · 闭合回路需回到 1", W)
    coords = {1: (0, 0), 2: (12, 0), 3: (18, 7), 4: (14, 16), 5: (4, 20), 6: (0, 12), 7: (-3, 4), 8: (8, 9)}
    panels = [
        (55, "Held–Karp 精确 DP（最优）", [1, 7, 6, 5, 4, 8, 3, 2, 1], 74, BLUE, BLUE_L, BLUE_B, "精确保证 · 与全排列对拍一致"),
        (815, "最近邻贪心 NN（启发式）", [1, 7, 6, 5, 4, 8, 2, 3, 1], 81, AMBER, AMBER_L, AMBER_B, "比最优高 (81−74)/74 ≈ 9.46%"),
    ]
    for left, title, route, cost, col, light, border, note in panels:
        shadow_card(d, (left, 150, left + 690, 680), WHITE, border, radius=22, width=2, shadow=False)
        d.rounded_rectangle((left + 18, 166, left + 672, 228), radius=15, fill=light)
        d.text((left + 38, 173), title, font=font(30, True), fill=col)
        # map coords
        minx, maxx, miny, maxy = -3, 18, 0, 20
        pw, ph = 610, 325
        scale = min(pw / (maxx - minx), ph / (maxy - miny))
        ox = left + 35 + (690 - 70 - (maxx - minx) * scale) / 2
        oy = 615
        def P(v):
            x, y = coords[v]
            return (ox + (x - minx) * scale, oy - (y - miny) * scale)
        # faint grid
        for gx in range(0, 21, 5):
            px, _ = P((gx, 0)) if False else (ox + (gx - minx) * scale, 0)
            d.line([(px, 280), (px, 622)], fill="#EEF2F7", width=1)
        for gy in range(0, 21, 5):
            _, py = (0, oy - (gy - miny) * scale)
            d.line([(ox, py), (ox + 21 * scale, py)], fill="#EEF2F7", width=1)
        # edges
        for i in range(len(route) - 1):
            a, b = route[i], route[i + 1]
            d.line([P(a), P(b)], fill=col, width=6)
            # arrowhead at 62% of segment
            x1, y1 = P(a); x2, y2 = P(b)
            tx, ty = x1 + 0.62 * (x2 - x1), y1 + 0.62 * (y2 - y1)
            ang = math.atan2(y2 - y1, x2 - x1)
            hs = 11
            for da in (2.55, -2.55):
                d.line([(tx, ty), (tx + hs * math.cos(ang + da), ty + hs * math.sin(ang + da))], fill=col, width=4)
        # nodes
        for v in coords:
            x, y = P(v)
            r = 23
            fill = col if v == 1 else WHITE
            outline = col if v == 1 else ("#1E3A8A" if col == BLUE else "#92400E")
            d.ellipse((x - r, y - r + 3, x + r, y + r + 3), fill="#E2E8F0")
            d.ellipse((x - r, y - r, x + r, y + r), fill=fill, outline=outline, width=4)
            center_text(d, (x - r, y - r, x + r, y + r), str(v), font(24, True), WHITE if v == 1 else INK)
        # footer text
        seq = " → ".join(str(x) for x in route)
        d.text((left + 30, 650), seq, font=font(22, True, True), fill=INK)
        d.text((left + 30, 230), f"总里程 {cost}   {note}", font=font(24, True), fill=col)
    img.save(os.path.join(OUT, "tsp_routes.png"))


def make_vrp_diagram():
    W, H = 1560, 870
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    header(d, "CVRP 示例 demo6：Clarke–Wright 节约法 + 每条路线 2-opt", "仓库为顶点 1；客户 2–6 需求均为 4；车辆容量 Q=10；输出为可行启发式解", W)
    routes = [
        ("车 1", [1, 2, 5, 1], "载重 8 / 10", "里程 34", BLUE, BLUE_L, BLUE_B),
        ("车 2", [1, 3, 6, 1], "载重 8 / 10", "里程 52", TEAL, TEAL_L, TEAL_B),
        ("车 3", [1, 4, 1], "载重 4 / 10", "里程 20", PURPLE, PURPLE_L, PURPLE_B),
    ]
    y = 170
    for name, seq, load, dist, col, light, border in routes:
        shadow_card(d, (80, y, 1480, y + 150), WHITE, border, radius=22, width=2, shadow=False)
        d.rounded_rectangle((102, y + 34, 248, y + 116), radius=16, fill=light)
        center_text(d, (102, y + 34, 248, y + 116), name, font(32, True), col)
        # route chain centered
        n = len(seq)
        total_w = n * 78 + (n - 1) * 128
        x = 340 + (640 - total_w) / 2 if False else 340
        # use variable spacing: stretches arrows nicely across 700px
        region_x0, region_x1 = 320, 1070
        step = (region_x1 - region_x0 - 78) / max(1, n - 1)
        pts = []
        for i, v in enumerate(seq):
            cx = region_x0 + i * step
            r = 39
            fill = col if v == 1 else WHITE
            outline = col if v == 1 else ("#1E3A8A" if v == 1 else col)
            d.ellipse((cx - r + 3, y + 36 + 3, cx + r + 3, y + 36 + r * 2 + 3), fill="#E2E8F0")
            d.ellipse((cx - r, y + 36, cx + r, y + 36 + 2 * r), fill=fill, outline=outline, width=4)
            center_text(d, (cx - r, y + 36, cx + r, y + 36 + 2 * r), str(v), font(27, True), WHITE if v == 1 else INK)
            pts.append((cx, y + 36 + r))
            if i > 0:
                px, py = pts[i - 1]
                arrow(d, (px + r + 10, py), (cx - r - 12, py), col, width=5, head=13)
            if v == 1:
                # small label below depot
                lbl = "仓库" if i == 0 else "返回"
                bb = d.textbbox((0, 0), lbl, font=font(18))
                d.text((cx - (bb[2] - bb[0]) / 2, y + 36 + 2 * r + 4), lbl, font=font(18), fill=col)
        # metrics right
        d.text((1120, y + 38), load, font=font(26, True), fill=INK)
        d.text((1120, y + 84), dist, font=font(26, True), fill=col)
        y += 175
    shadow_card(d, (80, 715, 1480, 820), NAVY, NAVY, radius=20, shadow=False)
    center_text(d, (100, 715, 1460, 820), "总里程 106 · 使用车辆 3 / 3 · 独立校验通过（每个客户一次、不超载、从仓库出发并返回）\n注意：这是启发式可行解，不保证全局最优。", font(26, True), WHITE, spacing=5)
    img.save(os.path.join(OUT, "vrp_routes.png"))


def make_heldkarp_chart():
    W, H = 1280, 760
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    header(d, "Held–Karp 状态压缩 DP：规模—耗时实测", "g++ 15.2 · Release · 随机整数坐标实例 · 单次运行计时", W)
    data = [(10, 0.18), (12, 0.87), (14, 4.29), (16, 22.43), (18, 106.15), (20, 523.56)]
    left, right, top, bottom = 170, 1200, 170, 610
    # log y axis from 0.1 to 1000 ms
    lo, hi = math.log10(0.1), math.log10(1000)
    def Y(v): return bottom - (math.log10(v) - lo) / (hi - lo) * (bottom - top)
    def X(i): return left + (right - left) * (i + 0.5) / len(data)
    for e in range(-1, 4):
        val = 10 ** e
        y = Y(val)
        d.line([(left, y), (right, y)], fill=GRID, width=2)
        s = f"{val:g} ms"
        bb = d.textbbox((0, 0), s, font=font(22))
        d.text((left - 18 - (bb[2] - bb[0]), y - 14), s, font=font(22), fill=MUTED)
    d.line([(left, top), (left, bottom), (right, bottom)], fill="#94A3B8", width=3)
    # area fill under polyline
    pts = [(X(i), Y(v)) for i, (n, v) in enumerate(data)]
    poly = [(pts[0][0], bottom)] + pts + [(pts[-1][0], bottom)]
    overlay = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    od = ImageDraw.Draw(overlay)
    od.polygon(poly, fill=(37, 99, 235, 35))
    img = Image.alpha_composite(img.convert("RGBA"), overlay).convert("RGB")
    d = ImageDraw.Draw(img)
    d.line(pts, fill=BLUE, width=7)
    for i, ((n, v), (px, py)) in enumerate(zip(data, pts)):
        d.ellipse((px - 13, py - 13, px + 13, py + 13), fill=BLUE, outline=WHITE, width=3)
        s = f"{v:g} ms"
        bb = d.textbbox((0, 0), s, font=font(25, True))
        d.text((px - (bb[2] - bb[0]) / 2, py - 46), s, font=font(25, True), fill="#1E3A8A")
        lab = f"n={n}"
        bb = d.textbbox((0, 0), lab, font=font(26, True))
        d.text((px - (bb[2] - bb[0]) / 2, bottom + 20), lab, font=font(26, True), fill=SLATE)
    d.text((70, 685), "纵轴为对数刻度：n 每增加 2，状态数约翻倍，实测耗时约变为原来的 4.7～5.2 倍；", font=font(24), fill=SLATE)
    d.text((70, 721), "与 O(n²·2ⁿ) 的指数趋势一致。n=20 时 dp 与 par 数组合计约 90 MB，空间开销显著。", font=font(24), fill=SLATE)
    img.save(os.path.join(OUT, "heldkarp_growth.png"))


def wrap_line(line, max_chars):
    out = []
    while len(line) > max_chars:
        cut = line.rfind(" ", 0, max_chars)
        if cut <= 0:
            cut = max_chars
        out.append(line[:cut])
        line = "      " + line[cut:].lstrip()
    out.append(line)
    return out


def make_terminal():
    src = os.path.join(OUT, "cli_demo_short.txt")
    with open(src, "r", encoding="utf-8") as f:
        raw = f.read().replace("\r\n", "\n").replace("\r", "\n")
    wrapped = []
    for line in raw.split("\n"):
        wrapped.extend(wrap_line(line.rstrip(), 103))
    while wrapped and not wrapped[-1].strip():
        wrapped.pop()
    f_cn = font(22, False, False)
    f_cn_bold = font(22, True, False)
    f_mono = font(22, False, True)
    line_h = 34
    width = 1480
    top = 68
    pad = 34
    height = top + pad + len(wrapped) * line_h + pad
    img = Image.new("RGB", (width, height), "#0B1220")
    d = ImageDraw.Draw(img)
    d.rectangle((0, 0, width, 46), fill="#1E293B")
    for i, col in enumerate(["#F87171", "#FBBF24", "#34D399"]):
        d.ellipse((22 + i * 32, 14, 40 + i * 32, 32), fill=col)
    d.text((140, 11), "routeopt CLI — Release 构建真实运行输出", font=font(21, True), fill="#CBD5E1")
    y = top
    for line in wrapped:
        if line.startswith("$ "):
            color = "#7DD3FC"
        elif "Held-Karp" in line or "总里程 : 74" in line or "总里程   : 106" in line or "cycle() -> true" in line:
            color = "#86EFAC"
        elif "路线" in line or line.strip().startswith("车 "):
            color = "#FDE68A"
        elif line.startswith("算法") or line.startswith("总里程") or line.startswith("耗时"):
            color = "#C4B5FD"
        else:
            color = "#CBD5E1"
        if line.startswith("$ "):
            ff = f_mono
        elif any(k in line for k in ("Held-Karp", "路线", "总里程", "算法", "车 ", "graph::cycle", "可行性")):
            ff = f_cn_bold
        else:
            ff = f_cn
        d.text((pad, y), line, font=ff, fill=color)
        y += line_h
    img.save(os.path.join(OUT, "cli_demo.png"))


if __name__ == "__main__":
    make_architecture()
    make_cycle_diagram()
    make_tsp_routes()
    make_vrp_diagram()
    make_heldkarp_chart()
    make_terminal()
    for fn in ["architecture.png", "cycle_demo.png", "tsp_routes.png", "vrp_routes.png", "heldkarp_growth.png", "cli_demo.png"]:
        with Image.open(os.path.join(OUT, fn)) as im:
            print(fn, im.size)
