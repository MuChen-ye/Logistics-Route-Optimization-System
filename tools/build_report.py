# -*- coding: utf-8 -*-
"""Build the Chinese discussion-class report (.docx) for routeopt.
Run with the bundled Python that provides python-docx:
  <bundled python> tools/build_report.py
"""
import os
import re
from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_ALIGN_VERTICAL
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_LINE_SPACING, WD_BREAK
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Pt, Cm, RGBColor, Inches

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "deliverables", "物流配送路径优化系统-讨论课报告.docx")
FIG = os.path.join(ROOT, "deliverables", "report_assets")
os.makedirs(os.path.join(ROOT, "deliverables"), exist_ok=True)

NAVY = RGBColor(0x0F, 0x2A, 0x43)
BLUE = RGBColor(0x1D, 0x4E, 0xD8)
TEAL = RGBColor(0x0F, 0x76, 0x6E)
DARK = RGBColor(0x1F, 0x29, 0x37)
GRAY = RGBColor(0x64, 0x74, 0x8B)
RED = RGBColor(0xB9, 0x1C, 0x1C)
CN_BODY = "宋体"
CN_HEAD = "微软雅黑"
LATIN_BODY = "Times New Roman"
LATIN_HEAD = "Segoe UI"
MONO = "Consolas"


def set_run_font(run, cn=CN_BODY, latin=LATIN_BODY, size=10.5, bold=False, color=DARK, italic=False):
    run.font.name = latin
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.italic = italic
    run.font.color.rgb = color
    rpr = run._element.get_or_add_rPr()
    rfonts = rpr.find(qn("w:rFonts"))
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.insert(0, rfonts)
    rfonts.set(qn("w:ascii"), latin)
    rfonts.set(qn("w:hAnsi"), latin)
    rfonts.set(qn("w:eastAsia"), cn)


def style_font(style, cn, latin, size, bold=False, color=DARK):
    style.font.name = latin
    style.font.size = Pt(size)
    style.font.bold = bold
    style.font.color.rgb = color
    rpr = style.element.get_or_add_rPr()
    rfonts = rpr.find(qn("w:rFonts"))
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.insert(0, rfonts)
    rfonts.set(qn("w:ascii"), latin)
    rfonts.set(qn("w:hAnsi"), latin)
    rfonts.set(qn("w:eastAsia"), cn)


def shade(element_pr, fill):
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    element_pr.append(shd)


def shade_cell(cell, fill):
    tcPr = cell._tc.get_or_add_tcPr()
    shade(tcPr, fill)


def set_cell_margins(cell, top=80, start=100, bottom=80, end=100):
    tc = cell._tc
    tcPr = tc.get_or_add_tcPr()
    tcMar = OxmlElement("w:tcMar")
    for tag, val in (("top", top), ("start", start), ("bottom", bottom), ("end", end)):
        node = OxmlElement("w:" + tag)
        node.set(qn("w:w"), str(val))
        node.set(qn("w:type"), "dxa")
        tcMar.append(node)
    tcPr.append(tcMar)


def add_field(paragraph, instr, font_size=9, color=GRAY):
    run = paragraph.add_run()
    set_run_font(run, CN_BODY, LATIN_BODY, font_size, False, color)
    fld_begin = OxmlElement("w:fldChar")
    fld_begin.set(qn("w:fldCharType"), "begin")
    instr_text = OxmlElement("w:instrText")
    instr_text.set(qn("xml:space"), "preserve")
    instr_text.text = instr
    fld_sep = OxmlElement("w:fldChar")
    fld_sep.set(qn("w:fldCharType"), "separate")
    placeholder = OxmlElement("w:t")
    placeholder.text = "1"
    fld_end = OxmlElement("w:fldChar")
    fld_end.set(qn("w:fldCharType"), "end")
    run._r.append(fld_begin)
    run._r.append(instr_text)
    run._r.append(fld_sep)
    run._r.append(placeholder)
    run._r.append(fld_end)


def add_bottom_border(paragraph, color="0D9488", size=12, space=4):
    pPr = paragraph._p.get_or_add_pPr()
    pbdr = OxmlElement("w:pBdr")
    bottom = OxmlElement("w:bottom")
    bottom.set(qn("w:val"), "single")
    bottom.set(qn("w:sz"), str(size))
    bottom.set(qn("w:space"), str(space))
    bottom.set(qn("w:color"), color)
    pbdr.append(bottom)
    pPr.append(pbdr)


doc = Document()

# ---------- page setup ----------
sec = doc.sections[0]
sec.page_width = Cm(21.0)
sec.page_height = Cm(29.7)
sec.top_margin = Cm(2.54)
sec.bottom_margin = Cm(2.54)
sec.left_margin = Cm(2.8)
sec.right_margin = Cm(2.6)
sec.header_distance = Cm(1.4)
sec.footer_distance = Cm(1.4)
sec.different_first_page_header_footer = True

# ---------- styles ----------
styles = doc.styles
normal = styles["Normal"]
style_font(normal, CN_BODY, LATIN_BODY, 10.5, False, DARK)
normal.paragraph_format.line_spacing = 1.5
normal.paragraph_format.space_after = Pt(3)
normal.paragraph_format.space_before = Pt(0)

for name, size, color, before, after in (("Heading 1", 17, NAVY, 16, 10), ("Heading 2", 14, BLUE, 13, 7), ("Heading 3", 12, TEAL, 10, 5)):
    st = styles[name]
    style_font(st, CN_HEAD, LATIN_HEAD, size, True, color)
    st.paragraph_format.space_before = Pt(before)
    st.paragraph_format.space_after = Pt(after)
    st.paragraph_format.keep_with_next = True
    st.paragraph_format.line_spacing = 1.2

# ---------- footer page number ----------
footer = sec.footer
fp = footer.paragraphs[0]
fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = fp.add_run("物流配送路径优化系统 · 讨论课研究报告    ")
set_run_font(r, CN_BODY, LATIN_BODY, 8.5, False, GRAY)
add_field(fp, "PAGE", 9, GRAY)
r2 = fp.add_run(" / ")
set_run_font(r2, CN_BODY, LATIN_BODY, 9, False, GRAY)
# NUMPAGES field
run = fp.add_run()
set_run_font(run, CN_BODY, LATIN_BODY, 9, False, GRAY)
for typ, txt in (("begin", None), ("instr", " NUMPAGES "), ("separate", None), ("text", "1"), ("end", None)):
    if typ == "instr":
        node = OxmlElement("w:instrText"); node.set(qn("xml:space"), "preserve"); run._r.append(node); node.text = txt
    elif typ == "text":
        node = OxmlElement("w:t"); run._r.append(node); node.text = txt
    else:
        node = OxmlElement("w:fldChar"); node.set(qn("w:fldCharType"), typ); run._r.append(node)

# header for non-cover pages
header = sec.header
hp = header.paragraphs[0]
hp.alignment = WD_ALIGN_PARAGRAPH.RIGHT
hr = hp.add_run("数据结构与算法（三级项目） · 讨论课报告")
set_run_font(hr, CN_HEAD, LATIN_HEAD, 8.5, False, GRAY)
add_bottom_border(hp, "CBD5E1", 4, 2)


# ---------- content helpers ----------
def add_para(text="", indent=True, align=WD_ALIGN_PARAGRAPH.JUSTIFY, size=10.5, color=DARK,
             bold=False, italic=False, space_before=0, space_after=3, line_spacing=1.5, cn=CN_BODY, latin=LATIN_BODY):
    p = doc.add_paragraph(style="Normal")
    p.alignment = align
    pf = p.paragraph_format
    pf.line_spacing = line_spacing
    pf.space_before = Pt(space_before)
    pf.space_after = Pt(space_after)
    if indent:
        pf.first_line_indent = Pt(size * 2)
    # parse **bold** markers
    parts = re.split(r"(\*\*.+?\*\*)", text)
    for part in parts:
        if not part:
            continue
        is_bold = part.startswith("**") and part.endswith("**")
        content = part[2:-2] if is_bold else part
        run = p.add_run(content)
        set_run_font(run, cn, latin, size, bold or is_bold, color, italic)
    return p


def bullet(text, size=10.5, color=DARK):
    p = doc.add_paragraph(style="Normal")
    p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    p.paragraph_format.left_indent = Pt(18)
    p.paragraph_format.first_line_indent = Pt(-12)
    p.paragraph_format.line_spacing = 1.45
    p.paragraph_format.space_after = Pt(2)
    run = p.add_run("• ")
    set_run_font(run, CN_BODY, LATIN_BODY, size, True, TEAL)
    parts = re.split(r"(\*\*.+?\*\*)", text)
    for part in parts:
        if not part:
            continue
        is_bold = part.startswith("**") and part.endswith("**")
        content = part[2:-2] if is_bold else part
        run = p.add_run(content)
        set_run_font(run, CN_BODY, LATIN_BODY, size, is_bold, color)
    return p


def heading(text, level):
    p = doc.add_heading(text, level=level)
    for run in p.runs:
        set_run_font(run, CN_HEAD, LATIN_HEAD, {1: 17, 2: 14, 3: 12}[level], True,
                     {1: NAVY, 2: BLUE, 3: TEAL}[level])
    if level == 1:
        add_bottom_border(p, "0D9488", 8, 4)
    return p


def formula(text):
    p = doc.add_paragraph(style="Normal")
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(3)
    p.paragraph_format.space_after = Pt(3)
    p.paragraph_format.line_spacing = 1.25
    run = p.add_run(text)
    set_run_font(run, "宋体", "Cambria Math", 10.5, False, NAVY, italic=True)
    return p


def code_block(text, size=8.8):
    p = doc.add_paragraph(style="Normal")
    p.paragraph_format.left_indent = Cm(0.35)
    p.paragraph_format.right_indent = Cm(0.25)
    p.paragraph_format.space_before = Pt(3)
    p.paragraph_format.space_after = Pt(5)
    p.paragraph_format.line_spacing = 1.05
    p.paragraph_format.keep_together = True
    pPr = p._p.get_or_add_pPr()
    shade(pPr, "F1F5F9")
    # left accent border
    pbdr = OxmlElement("w:pBdr")
    left = OxmlElement("w:left")
    left.set(qn("w:val"), "single"); left.set(qn("w:sz"), "18"); left.set(qn("w:space"), "8"); left.set(qn("w:color"), "0D9488")
    pbdr.append(left)
    pPr.append(pbdr)
    run = p.add_run(text)
    set_run_font(run, MONO, MONO, size, False, RGBColor(0x1E, 0x29, 0x3B))
    return p


def caption(text, before=2, after=6):
    p = doc.add_paragraph(style="Normal")
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(before)
    p.paragraph_format.space_after = Pt(after)
    p.paragraph_format.line_spacing = 1.1
    run = p.add_run(text)
    set_run_font(run, CN_HEAD, LATIN_HEAD, 9, True, GRAY)
    return p


def figure(filename, width_cm, cap):
    p = doc.add_paragraph(style="Normal")
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(6)
    p.paragraph_format.space_after = Pt(2)
    p.paragraph_format.keep_with_next = True
    run = p.add_run()
    run.add_picture(os.path.join(FIG, filename), width=Cm(width_cm))
    caption(cap, before=2, after=8)


def table(headers, rows, widths=None, size=9, header_fill="0F2A43", align_center_cols=None):
    # 表题应和紧随其后的表格留在同一页
    if doc.paragraphs:
        doc.paragraphs[-1].paragraph_format.keep_with_next = True
    t = doc.add_table(rows=1, cols=len(headers))
    t.style = "Table Grid"
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    t.autofit = False
    hdr = t.rows[0].cells
    trPr = t.rows[0]._tr.get_or_add_trPr()
    tblHeader = OxmlElement("w:tblHeader")
    tblHeader.set(qn("w:val"), "true")
    trPr.append(tblHeader)
    cantSplit = OxmlElement("w:cantSplit")
    trPr.append(cantSplit)
    for i, h in enumerate(headers):
        hdr[i].text = ""
        shade_cell(hdr[i], header_fill)
        set_cell_margins(hdr[i], 70, 80, 70, 80)
        hdr[i].vertical_alignment = WD_ALIGN_VERTICAL.CENTER
        p = hdr[i].paragraphs[0]
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_after = Pt(0)
        p.paragraph_format.line_spacing = 1.05
        run = p.add_run(str(h))
        set_run_font(run, CN_HEAD, LATIN_HEAD, size, True, RGBColor(0xFF, 0xFF, 0xFF))
    for ri, row in enumerate(rows):
        cells = t.add_row().cells
        rowPr = t.rows[-1]._tr.get_or_add_trPr()
        rowPr.append(OxmlElement("w:cantSplit"))
        for ci, val in enumerate(row):
            cells[ci].text = ""
            set_cell_margins(cells[ci], 55, 80, 55, 80)
            if ri % 2 == 1:
                shade_cell(cells[ci], "F1F5F9")
            cells[ci].vertical_alignment = WD_ALIGN_VERTICAL.CENTER
            p = cells[ci].paragraphs[0]
            p.paragraph_format.space_after = Pt(0)
            p.paragraph_format.line_spacing = 1.1
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER if (align_center_cols is None or ci in align_center_cols) else WD_ALIGN_PARAGRAPH.LEFT
            run = p.add_run(str(val))
            set_run_font(run, CN_BODY, "Segoe UI", size, False, DARK)
    if widths:
        for row in t.rows:
            for i, w in enumerate(widths):
                row.cells[i].width = Cm(w)
    # 尽量让一张表保持在同一页；若确实超页，表头行已设置为跨页重复。
    for row in t.rows[:-1]:
        for cell in row.cells:
            for para in cell.paragraphs:
                para.paragraph_format.keep_with_next = True
    # spacing after table
    sp = doc.add_paragraph(style="Normal")
    sp.paragraph_format.space_after = Pt(0)
    sp.paragraph_format.line_spacing = 1.0
    sp.add_run("").font.size = Pt(3)
    return t



# -*- coding: utf-8 -*-
# ============================================================
# COVER
# ============================================================
doc.add_paragraph()
p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("数据结构与算法（三级项目）"); set_run_font(r, CN_HEAD, LATIN_HEAD, 17, True, TEAL)
p.paragraph_format.space_after = Pt(6)
p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("讨 论 课 研 究 报 告"); set_run_font(r, CN_HEAD, LATIN_HEAD, 32, True, NAVY)
p.paragraph_format.space_after = Pt(12)
p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
add_bottom_border(p, "0D9488", 18, 6)
p.paragraph_format.space_after = Pt(24)
p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("基于邻接数组无向图的\n物流配送路径优化系统设计与实现"); set_run_font(r, CN_HEAD, LATIN_HEAD, 24, True, BLUE)
p.paragraph_format.line_spacing = 1.35
p.paragraph_format.space_after = Pt(10)
p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("——graph<T>::cycle() 判环 · Held–Karp 精确 TSP · Clarke–Wright 小规模 CVRP"); set_run_font(r, CN_BODY, LATIN_BODY, 11, False, GRAY)
p.paragraph_format.space_after = Pt(34)

# Official-style cover information grid: four group members, grades, instructors and date.
cover = doc.add_table(rows=5, cols=5)
cover.style = "Table Grid"
cover.alignment = WD_TABLE_ALIGNMENT.CENTER
cover.autofit = False
cover_rows = [
    ("姓　　名", ["__________", "__________", "__________", "__________"]),
    ("学　　号", ["__________", "__________", "__________", "__________"]),
    ("成　　绩", ["", "", "", ""]),
    ("指导教师", None),
    ("时　　间", None),
]
for ri, (label, vals) in enumerate(cover_rows):
    row = cover.rows[ri]
    row.height = Cm(1.15)
    # render the label vertically as in the course template
    c0 = row.cells[0]
    shade_cell(c0, "0F2A43")
    c0.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
    p0 = c0.paragraphs[0]; p0.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p0.paragraph_format.space_before = Pt(1); p0.paragraph_format.space_after = Pt(1)
    p0.paragraph_format.line_spacing = 1.0
    r0 = p0.add_run("\n".join(label.replace("　　", ""))); set_run_font(r0, CN_HEAD, LATIN_HEAD, 10.5, True, RGBColor(0xFF, 0xFF, 0xFF))
    if vals is None:
        merged = row.cells[1].merge(row.cells[4])
        shade_cell(merged, "F8FAFC")
        merged.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
        pm = merged.paragraphs[0]; pm.alignment = WD_ALIGN_PARAGRAPH.CENTER
        pm.paragraph_format.space_before = Pt(2); pm.paragraph_format.space_after = Pt(2)
        pm.paragraph_format.line_spacing = 1.0
        txt = "2026 年 12 月" if label == "时　　间" else "________________　　________________"
        rm = pm.add_run(txt); set_run_font(rm, CN_BODY, LATIN_BODY, 11.5, False, DARK)
    else:
        for ci, val in enumerate(vals, start=1):
            cell = row.cells[ci]
            if ri % 2 == 0:
                shade_cell(cell, "F8FAFC")
            cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
            pc = cell.paragraphs[0]; pc.alignment = WD_ALIGN_PARAGRAPH.CENTER
            pc.paragraph_format.space_before = Pt(2); pc.paragraph_format.space_after = Pt(2)
            pc.paragraph_format.line_spacing = 1.0
            rc = pc.add_run(val); set_run_font(rc, CN_BODY, LATIN_BODY, 11.2, False, DARK)
for row in cover.rows:
    for ci, w in enumerate([1.9, 3.35, 3.35, 3.35, 3.35]):
        row.cells[ci].width = Cm(w)

doc.add_paragraph()
p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("项目名称：物流配送路径优化系统（routeopt）　|　燕山大学 · 软件工程专业 · 2025 级"); set_run_font(r, CN_BODY, LATIN_BODY, 10.0, False, GRAY)

doc.add_page_break()

# ============================================================
# ABSTRACT
# ============================================================
p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("摘  要"); set_run_font(r, CN_HEAD, LATIN_HEAD, 18, True, NAVY)
p.paragraph_format.space_before = Pt(12); p.paragraph_format.space_after = Pt(20)
add_para("针对课程要求用邻接数组补全教材图类并设计应用，本文实现了一个无向图数据结构与物流配送路径优化系统 routeopt。数据结构部分以“每顶点一条按邻点编号升序排列的动态数组”表示邻接数组，设计加权无向类 arrayWGraph<T> 与无权无向类 arrayGraph，二者复用抽象基类 graph<T> 的接口；在基类中以迭代深度优先搜索实现公有方法 cycle()，用 visited 与 parent 数组在所有连通分量上判定环，并给出正确性证明及 O(n+e) 时间、O(n) 辅助空间复杂度。应用部分将配送路网建模为 arrayWGraph<long long> 上的完全加权无向图，面向对称 TSP 实现 Held–Karp 状态压缩动态规划、全排列、最近邻与 2-opt；面向小规模带容量车辆路径问题 CVRP 实现 Clarke–Wright 节约法与逐路线 2-opt，并提供独立可行性校验。系统采用 C++17、CMake 与零第三方依赖的工程形态。测试中 graph::cycle() 与并查集在 300 组随机图上逐一一致，TSP 的 DP 与全排列在 40 组随机实例上最优值完全一致；演示算例中 demo8 的精确最优里程为 74，最近邻为 81，经 2-opt 改进为 75；CVRP 示例得到 3 条可行路线、总里程 106。实验表明精确算法在小规模上保证最优但呈指数增长，启发式以可控质量损失换取可扩展性。", indent=True)
p = doc.add_paragraph(style="Normal"); p.paragraph_format.space_before = Pt(14)
r = p.add_run("关键词："); set_run_font(r, CN_HEAD, LATIN_HEAD, 10.5, True, NAVY)
r = p.add_run("邻接数组；无向图判环；Held–Karp；2-opt；容量约束车辆路径问题"); set_run_font(r, CN_BODY, LATIN_BODY, 10.5, False, DARK)

p = doc.add_paragraph(style="Normal"); p.paragraph_format.space_before = Pt(26)
p.alignment = WD_ALIGN_PARAGRAPH.LEFT
r = p.add_run("Abstract  "); set_run_font(r, "Segoe UI", "Segoe UI", 10.5, True, NAVY)
r = p.add_run("This project implements adjacency-array representations of undirected graphs and applies them to logistics route optimization. The weighted class arrayWGraph<T> stores, for every vertex, a sorted dynamic array of incident arcs; arrayGraph reuses it with Boolean weights. A representation-independent iterative DFS method graph<T>::cycle() detects cycles in O(n+e) time and O(n) extra space, with a two-direction correctness proof. The application builds a complete weighted undirected graph for symmetric TSP and small capacitated VRP instances: exact Held–Karp dynamic programming and exhaustive enumeration are compared with nearest-neighbour and 2-opt heuristics for TSP, while Clarke–Wright savings with per-route 2-opt solves the CVRP demonstration. Differential tests, feasibility validation and reproducible measurements support the implementation."); set_run_font(r, "Segoe UI", "Segoe UI", 9.8, False, GRAY)

doc.add_page_break()

# ============================================================
# TOC
# ============================================================
p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
r = p.add_run("目  录"); set_run_font(r, CN_HEAD, LATIN_HEAD, 18, True, NAVY)
p.paragraph_format.space_before = Pt(12); p.paragraph_format.space_after = Pt(16)
tocp = doc.add_paragraph(style="Normal")
add_field(tocp, 'TOC \\o "1-3" \\h \\z \\u', 10.5, DARK)
tocp.paragraph_format.line_spacing = Pt(1)
tocp.paragraph_format.space_before = Pt(0)
tocp.paragraph_format.space_after = Pt(0)

# ============================================================
# PREFACE
# ============================================================
_preface = heading("前 言", 1)
_preface.paragraph_format.page_break_before = True
add_para("图是计算机科学描述“对象及其关系”的基本数学模型。教材第 16 章给出了图的邻接矩阵与邻接链表实现，并把四个邻接数组图类留给学生自行设计。本次三级项目以抽象类 graph<T> 的复用为起点，要求使用邻接数组实现无向加权图与无向无权图，在基类上增加无向图判环方法 cycle()，给出正确性证明与复杂度分析，并选择一个真实应用把所设计的图类用起来。")
add_para("经小组讨论与抽签，本项目选择做无向分支：实现 arrayWGraph<T> 与 arrayGraph，只研究无向简单图上的判环，不实现有向图及定制 DFS。应用选题为物流配送路径优化。其原因是：配送路网天然可建模为顶点表示配送点、边权表示行驶距离的加权无向图，而旅行商问题 TSP 与带容量约束的车辆路径问题 CVRP 都是图论与运筹优化的经典问题。与一般的信息管理系统相比，该选题的图结构不是装饰：距离矩阵以自己实现的 arrayWGraph<long long> 保存，所有求解器都通过图类的 getWeight、numberOfVertices 等接口取数。")
add_para("物流配送优化属于 NP 难问题：精确求解随规模指数增长，规模较大时必须在可接受时间内用启发式给出近似解。本项目没有停留在单一算法调用，而是同时实现精确与近似两类方法，在小规模上以暴力枚举、并查集、独立代价重算作为对拍基准，在演示算例上定量比较解的质量与运行时间。报告的主要工作包括：① 设计有序动态数组形式的邻接数组图类，覆盖教材规定的原语操作；② 给出 graph<T>::cycle() 的迭代 DFS 设计、两方向正确性证明与复杂度；③ 建立 TSP/小规模 CVRP 的图模型并实现 Held–Karp、全排列、最近邻、2-opt、Clarke–Wright 节约法；④ 进行单元测试、随机对拍、规模实验并讨论算法适用边界。")
add_para("按照课程两次讨论课的安排，本报告把两个阶段的工作合并呈现：第一次讨论课聚焦图的概念、邻接数组存储模型、类框架与接口设计，形成 §1.1～§1.3 的主体；第二次讨论课在既定结构上完成算法编码、正确性证明、复杂度分析、应用实例、测试与性能实验，对应 §1.3.3、§1.4 及附录源代码。因此报告不仅说明“类长什么样”，也回答“为什么这样设计、如何证明正确、实测代价如何”。")
add_para("项目组按四个角色协同推进，具体姓名与贡献比例由各成员在附录 A 的手写签字表中确认：**成员 A（图类与底层实现）**负责抽象接口梳理、arrayWGraph<T>/arrayGraph 的存储、迭代器、异常处理与整体联调；**成员 B（判环算法与理论）**负责 graph<T>::cycle() 的迭代 DFS、正确性证明、复杂度分析与 300 组随机对拍；**成员 C（物流应用算法）**负责算例建模、Held–Karp、最近邻/2-opt、Clarke–Wright 节约法与可行性校验；**成员 D（测试、实验与文档）**负责命令行集成、自动测试、性能实验、图表、报告与答辩材料。")

# ============================================================
# BODY
# ============================================================
p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before = Pt(10); p.paragraph_format.space_after = Pt(4)
r = p.add_run("正  文"); set_run_font(r, CN_HEAD, LATIN_HEAD, 20, True, NAVY)

heading("1.1 研究内容的基本原理", 2)
heading("1.1.1 图抽象数据类型与邻接数组", 3)
add_para("一个无向图可记为 G=(V,E)，其中 V={1,2,…,n} 为顶点集，E 为无序顶点对构成的边集。若每条边 e=(u,v) 还带有权值 w(e)，则称 G 为加权无向图。教材程序 16-1 把图的公共操作抽象为模板类 graph<T>，本项目完整保留其 12 个纯虚函数：numberOfVertices、numberOfEdges、existsEdge、insertEdge、eraseEdge、degree、inDegree、outDegree、directed、weighted、iterator、output。bfs、dfs、connected 等算法只通过公有的 iterator() 访问邻接点，因此不依赖底层存储表示。")
add_para("图的三种常见存储各有权衡：邻接矩阵用二维数组保存任意两点间的权，查询 O(1)，但空间为 O(n²)，稀疏图上大量位置为空；邻接链表以指针把同一顶点的邻边串起来，空间 O(n+e) 且动态插删方便，但指针跳转不连续、遍历缓存不友好；紧凑 CSR 数组把全部邻点连续存放，遍历快且省内存，但插入或删除一条边需要搬移 O(n+e) 个元素。教材要求在保留动态 insertEdge/eraseEdge 语义的前提下命名为“邻接数组”，故本项目选择折中且最直白的形态：每个顶点 v 维护一条有序动态数组 adj[v]=vector<Arc>，Arc 记录邻点 to 与权 w，元素始终按 to 升序排列。只有真实存在的边才占空间，因此总空间为 O(n+2e)=O(n+e)，遍历时连续扫描数组，且邻点顺序确定、测试可复现。")
add_para("接口语义与教材 adjacencyWGraph<T> 保持一致：顶点编号为 1..n；插入不存在边时在两端的有序数组中各插入一个 Arc 并令边数加一；重复插入同一对顶点只更新已有权值，不产生重边、不改变边数；删除不存在的边为空操作；自环 v1=v2 被拒绝并抛出异常，因此所有对象始终是简单图。无向边在 adj[u] 与 adj[v] 各存一份，但逻辑上只计一条边，故度数和恒为 2e。无权类 arrayGraph 采用与教材 adjacencyGraph : adjacencyWGraph<bool> 相同的复用思路，继承 arrayWGraph<bool>，以 true 表示边存在并令 weighted() 返回 false，仅需重写 insertEdge 与 weighted 两个接口。")
caption("表 1  arrayWGraph<T> 原语操作的时间复杂度（deg 表示对应顶点的度）", before=4, after=3)
table(["操作", "实现要点", "时间复杂度"], [
    ["existsEdge(i,j) / getWeight", "在 adj[i] 上二分查找 j", "O(log deg(i))"],
    ["insertEdge(i,j,w)", "两端定界插入并保持有序；重复边仅更新", "O(deg(i)+deg(j))"],
    ["eraseEdge(i,j)", "两端二分定位后调用 vector::erase", "O(deg(i)+deg(j))"],
    ["degree / inDegree / outDegree", "直接读取 adj[v].size()", "O(1)"],
    ["iterator(v) / next()", "游标指向有序数组下标，逐项前进", "O(1) / O(1)"],
    ["扫描 v 的全部邻边", "按下标顺序遍历 adj[v]", "O(deg(v))"],
    ["整图存储空间", "n+1 个 vector 与 2e 个 Arc", "O(n+e)"],
], widths=[4.9, 6.4, 3.6], size=8.8, align_center_cols=[2])

heading("1.1.2 无向图判环的基本原理", 3)
add_para("无向图中的环是由至少三个不同顶点组成的闭合通路，例如 v1-v2-v3-v1；由于不允许自环与重边，本项目中的环长度至少为 3，孤立点与仅含一条边的图均无环。设对图做深度优先搜索时，每个顶点第一次被发现所经过的边组成 DFS 生成森林。树边把新顶点接入森林；当从当前顶点 u 扫描到邻点 v 时，若 v 已被访问且 v 不是 u 的父结点 parent[u]，则 (u,v) 不是树边，沿树边回溯可得到 u 到 v 的另一条路径，再加上 (u,v) 就闭合为一个环。反之，若一次搜索中从未遇到这样的边，所有边都只能是树边或父子间的回退边，图就是森林，不含环。")
add_para("实现时尤其要注意：在无向图中沿树边从子结点回看父结点是正常回退，不能误判为环，因此需要 parent 数组排除父边；而对只有一个连通分量的图从某个点出发即可，整个图可能不连通，所以外层必须对每个尚未访问的顶点启动一次 DFS。本项目采用显式栈的迭代 DFS，避免大规模链状图递归过深导致调用栈溢出；顶点入栈时即标记 visited，以防同一点被多个邻点重复压栈。")

heading("1.1.3 旅行商问题 TSP 与 Held–Karp 动态规划", 3)
add_para("给定 n 个配送点及两两距离，一名快递员从仓库 1 出发，访问其余每个客户恰好一次并回到仓库，求总行驶距离最小的闭合回路。该问题可建模为顶点集 {1,2,…,n}、边权为 d(i,j) 的完全加权无向图上的哈密顿回路问题。本项目采用对称距离：由欧氏坐标计算 d(i,j)=round(sqrt((xi−xj)²+(yi−yj)²))，满足 d(i,j)=d(j,i)。任意闭合回路总可以旋转顶点顺序使起点为 1，因此搜索只需排列顶点 2..n。若枚举全部排列并对每个回路累加首尾闭合距离，则需 (n−1)! 次评估，仅适合极小规模对拍。")
add_para("Held–Karp 算法利用子集动态规划消除重复计算。设 m=n−1，把除起点 1 外的客户编号为位掩码的 m 个比特；状态 dp[S][j] 表示从顶点 1 出发、恰好经过集合 S 中各客户一次、最后停在客户 j 的最短路径长度，其中 j∈S。初始时只访问一个客户，只能从仓库直达：dp[{j}][j]=d(1,j)。对一般状态，枚举到达 j 之前访问的客户 i，有状态转移与最终答案：")
formula("dp[S][j] = min i∈S\\{j} { dp[S\\{j}][i] + d(i,j) }")
formula("OPT = min j∈{1..m} { dp[{1..m}][j] + d(j+1,1) }")
add_para("每个状态最多从 m−1 个前驱转移，共约 m·2^m 个状态，故时间 O(n²·2^n)，空间 O(n·2^n)。本项目在二维数组 dp 中用 signed char par 记录每个状态的最优前驱，最优终点确定后沿 par 逆向回溯并反转即可得到一条最优路线。程序对 DP 强制限制 n≤20，超出时提示改用启发式；全排列仅允许 n≤10，主要用于小规模对拍。")
add_para("启发式方面，最近邻算法（NN）从仓库出发，每步在未访问客户中选择距当前位置最近者，距离相同取编号较小者，n−1 步后返回仓库，共约 O(n²) 次距离比较。它每次做局部最优选择，可能因早期选择不利而得到较长回路，且没有最优性保证。2-opt 局部搜索在当前对称回路中尝试交换边：若反转路径片段 t[i..j] 后满足")
formula("d(t[i−1],t[j]) + d(t[i],t[j+1]) < d(t[i−1],t[i]) + d(t[j],t[j+1])")
add_para("则用反转后的回路替换原回路，因为对称图中路径内部方向颠倒不改变内部边权总和，只有这两条边界边变化。算法反复扫描所有 i<j 的片段，只接受严格缩短的交换，直到一轮完整扫描没有改进。由于可能的回路数有限且严格改进不会循环，算法必然终止并得到 2-opt 局部最优；它仍然只是启发式，不能保证全局最优。本项目以最近邻回路作为 2-opt 的初始解，并记录总里程不增的改进过程。")

heading("1.1.4 带容量约束的车辆路径问题 CVRP 与节约法", 3)
add_para("当客户需求不能被一辆车一次送完时，需要多辆车协同配送。带容量约束的车辆路径问题（Capacitated VRP）给定仓库顶点 1、客户 2..n、每名客户需求量 qi、各车相同容量 Q，要求把每个客户分配到若干条路线中：每个客户恰好被一辆车服务一次；每条路线从仓库出发、按某种顺序访问所属客户、最后回到仓库；单条路线总需求不超过 Q；目标是最小化所有路线的总里程。它包含 TSP 作为特例，属于 NP 难组合优化问题。本项目采用仓库与客户间距离对称、车辆同型的经典小规模模型。")
add_para("Clarke–Wright 节约法从“每个客户单独派一辆车往返仓库”的可行解出发。若把原本分别服务客户 i 与 j 的两趟合并为同一辆车依次访问，可节省一段往返仓库的路程，定义节约值")
formula("s(i,j) = d(1,i) + d(1,j) − d(i,j)")
add_para("算法计算所有客户对的节约值并按降序排序（同值时按编号字典序），使合并收益最大的客户对优先考虑。初始每条路线只含一个客户。依次检查每个客户对 (i,j)：若 i 与 j 当前已在同一条路线则跳过；若 i 不是所在路线的端点或 j 不是所在路线的端点则跳过，因为只有端点才能在不拆散现有次序的前提下接在一起；若两条路线客户总需求之和超过容量 Q 则跳过；否则把第一条路线经必要的翻转调整为以 i 结尾，把第二条路线调整为以 j 开头，首尾拼接并更新每个客户所属路线及载重。全部候选处理完毕后，对每条含至少 3 个客户的路线调用 2-opt 改善访问顺序，因不改变客户集合故不会破坏容量可行性。最后输出时在每条路线首尾补上仓库 1。")
add_para("节约法本质上是带可行性检查的贪心构造，不保证全局最优，因此本项目另写完全独立的 validate_vrp 校验器：检查路线首尾是否为仓库、内部顶点是否均为合法客户、每个客户是否恰好出现一次、各路线载重是否不超过容量、每条相邻边是否存在，并独立累加总里程与求解器报告值核对。只有全部条件成立才输出“可行”。")

heading("1.2 所采用的研究方法及相关工具", 2)
add_para("本研究综合采用文献与教材研读、面向对象与泛型编程、测试驱动与差分验证、实验测量四类方法。首先精读教材第 16 章程序 16-1 及邻接矩阵、邻接链表实现，明确每个接口的前置条件、异常语义与异常安全要求，再比较不同数组形态后确定数据结构。编码时把图结构与上层应用彻底解耦：图类只依赖模板参数 T 与标准库容器，TSP/VRP 只依赖 arrayWGraph 的公有接口，便于替换内部存储或增加新算法。")
add_para("验证采用多重独立基准：判环结果与并查集（添加一条边时若两端已连通则必成环）在随机图上对拍；TSP 的 Held–Karp 结果与枚举所有排列逐一比较；启发式结果一方面与精确最优比较，另一方面用独立函数重新累加路线长度；CVRP 随机测试由独立校验器判断可行性。性能实验固定编译选项与硬件环境，用 chrono::steady_clock 记录毫秒数，并明确区分“精确最优”与“启发式近似”，不把实验数据外推到未测试规模。所用工具与版本如表 2。")
caption("表 2  开发环境与工具", before=4, after=3)
table(["类别", "工具 / 标准", "用途与说明"], [
    ["编程语言", "C++17（模板、STL）", "图类与应用均以头文件模板实现，无第三方库"],
    ["编译器", "GCC 15.2（MSYS2 UCRT64）", "默认 Release 优化；开启 -Wall -Wextra -Wpedantic"],
    ["构建系统", "CMake + Ninja", "配置、构建 routeopt 与三组测试，ctest 统一执行"],
    ["运行环境", "Windows 终端（UTF-8）", "宽字符路径兼容中文目录；零外部依赖"],
    ["测试工具", "自写断言框架 + std::mt19937", "固定种子可复现；无第三方测试框架"],
], widths=[2.6, 5.0, 8.0], size=8.7, align_center_cols=[0, 1])

heading("1.3 项目的方案设计", 2)
heading("1.3.1 总体架构与模块划分", 3)
add_para("系统取名为 routeopt（Route Optimization），采用“命令行层—应用算法层—图数据结构层”的三层架构，如图 1 所示。CLI 负责解析子命令与参数、捕获异常并统一输出；应用层中的 instance.hpp 负责把配送算例转换为完全加权无向图，tsp.hpp 与 vrp.hpp 分别实现两类路径优化算法；最底层的 graph<T>、arrayWGraph<T>、arrayGraph 既支撑物流应用，也直接为 cycle 命令提供无向图判环能力。各文件职责见表 3。")
figure("architecture.png", 15.4, "图 1  routeopt 总体架构：抽象图类与物流应用的分层协作")
caption("表 3  代码模块与职责", before=3, after=3)
table(["文件", "层次", "主要职责"], [
    ["include/graph.h", "图抽象层", "教材 12 个纯虚接口；bfs/dfs/connected；新增 cycle() 迭代 DFS"],
    ["include/arrayWGraph.h", "图实现层", "加权无向图的邻接数组（有序 vector<Arc>），增删改查与迭代器"],
    ["include/arrayGraph.h", "图实现层", "继承 arrayWGraph<bool> 的无权无向图，复用接口与 cycle()"],
    ["include/edge.h 等", "辅助层", "edge<T>、weightedEdge、unweightedEdge、vertexIterator<T>"],
    ["include/route/instance.hpp", "应用支撑层", "解析 TSPLIB 风格文件，计算 EUC_2D 距离矩阵并构图"],
    ["include/route/tsp.hpp", "应用算法层", "Held–Karp、全排列、最近邻、2-opt 及路线长度核验"],
    ["include/route/vrp.hpp", "应用算法层", "Clarke–Wright 节约法、逐路线 2-opt、validate_vrp"],
    ["src/main.cpp", "接口层", "routeopt info / tsp / vrp / cycle 四个子命令与结果输出"],
    ["tests/test_graph.cpp 等", "测试层", "基础操作、手造环、随机对拍、可行性校验等自动测试"],
], widths=[4.6, 2.7, 8.3], size=8.5, align_center_cols=[1])

heading("1.3.2 图类的数据结构与关键实现", 3)
add_para("图类之间的继承与模板实例化关系可表示为下列层次。arrayGraph 继承 arrayWGraph<bool> 后自动获得全部存储与遍历代码，仅把布尔权固定为 true 并将 weighted() 置为 false。物流应用中使用 arrayWGraph<long long>：距离可能为 0（例如两个坐标重合的点），因此构造时把 noEdge 哨兵设为 −1 而不是默认的 0，避免把合法的零距离边误认为不存在。")
code_block("graph<bool>          ──► arrayWGraph<bool>          ──► arrayGraph\n                                            (weighted=false)\ngraph<long long>     ──► arrayWGraph<long long>     （物流应用：距离图）")
add_para("arrayWGraph<T> 内部维护顶点数 n、边数 e、哨兵 noEdge 以及 vector<vector<Arc>> adj，其中 adj[v] 即顶点 v 的邻接数组。私有辅助函数 putArc(u,v,w) 用 std::lower_bound 在 adj[u] 中按 to 二分定位：若已有相同邻点则仅改写 w 并返回 false，否则在有序位置插入新 Arc 并返回 true；eraseArc 同理，只有确实找到边时才删除。加权图公有 insertEdge 先校验两个端点合法且互异，再分别向两个方向 putArc；仅当正向插入产生新边时边数 e 加一，从而保证重复插入只更新权值。加权图公有 eraseEdge 只有当两个方向都确实删除了弧时才把 e 减一；删除不存在的边直接返回。为保证封装性，构造函数校验顶点数与哨兵，不合法时抛 invalid_argument。")
add_para("iterator(v) 返回一个实现 vertexIterator<T> 接口的轻量游标对象，内部保存 const arrayWGraph&、当前顶点 v 与数组下标 idx；next() 每调用一次返回 adj[v][idx++].to，到达末尾返回 0。教材风格的 bfs、dfs、connected 以及本项目新增的 cycle 都只使用该迭代器逐个取邻点，从不访问 adj 成员，因此这些算法对所有 graph<T> 子类均适用，体现了“数据表示与算法分离”的抽象数据类型思想。异常处理使用 std::invalid_argument、std::out_of_range、std::logic_error 等标准异常；graph<T> 析构函数声明为 virtual，保证通过基类指针释放派生对象时行为正确。")

heading("1.3.3 graph<T>::cycle() 的算法、正确性证明与复杂度", 3)
add_para("cycle() 是定义在抽象基类 graph<T> 上的非虚成员函数，无向图与有向图的子类都可继承它；方法入口先检查 directed()，若为有向图则抛出 logic_error，因为本方法按无向图邻接对称的语义设计。其核心伪代码如下：")
code_block("bool graph<T>::cycle() {\n    if (directed()) throw logic_error(...);\n    n = numberOfVertices();\n    visited[1..n] = false; parent[1..n] = 0; stack s;\n    for (start = 1; start <= n; ++start) {\n        if (visited[start]) continue;\n        visited[start] = true; parent[start] = 0; s.push(start);\n        while (!s.empty()) {\n            u = s.top(); s.pop();\n            it = iterator(u);\n            while ((v = it->next()) != 0) {\n                if (!visited[v]) {\n                    visited[v] = true; parent[v] = u; s.push(v);\n                } else if (v != parent[u]) {\n                    delete it; return true;      // 找到闭合环的边\n                }\n            }\n            delete it;\n        }\n    }\n    return false;                                // 所有分量均为树/森林\n}")
add_para("图 2 以实例 instances/cycle_example.txt 说明执行过程。该图有 6 个顶点与 6 条边：四边形 1-2-3-4-1 构成一个环，4-5-6 是挂在顶点 4 上的尾链。按邻接数组升序扫描，从 1 出发时先把 2、4 压栈，随后从 4 发现 3、5，从 5 发现 6；处理到 3 时，邻点 4 是父结点被跳过，而邻点 2 虽已访问却满足 2≠parent[3]=4，因此立即判定有环并返回 true。树边 3-4、4-1、1-2 与检测到的非树边 2-3 恰好闭合环 1→2→3→4→1。")
figure("cycle_demo.png", 13.4, "图 2  无向图判环示例：红色虚线为非树边 (v2,v3)，与 DFS 树路径构成简单环")
add_para("**定理（正确性）** 对任意由 arrayGraph 或 arrayWGraph 表示的有限无向简单图，graph<T>::cycle() 返回 true 当且仅当该图至少含有一个环。证明分两个方向：")
add_para("**（充分性：返回 true ⇒ 有环）** 算法仅在扫描顶点 u 的某个邻点 v 时返回 true，此时 visited[v] 已为真且 v≠parent[u]。首先，parent 指针指向每个非根顶点第一次被发现时的前驱，因此构成以各次搜索起点为根的 DFS 生成森林，且每个顶点的 parent 不会再被修改。若 (u,v) 是树边，则 v 应是在本次扫描中首次被发现并令 parent[v]=u，之后算法继续处理后续邻点而不会回到同一邻点再次判断（简单图每个邻点在 adj[u] 中只出现一次），故返回 true 时 (u,v) 不是树边。又因 v 不是父结点，树中从 u 到 v 的路径长度至少为 2；根据树结构，u 是 v 的后代或 v 是已发现的其他分支顶点，无论哪种情况，树上 u 与 v 之间存在唯一的简单路径 P，且 P 不含边 (u,v)（否则 (u,v) 会是树边或 v=parent[u]）。于是 P 加边 (u,v) 构成一个长度至少为 3 的简单环。")
add_para("**（必要性：有环 ⇒ 返回 true）** 采用逆否命题：若算法返回 false，证明图中无环。返回 false 意味着每个顶点最终都被外层循环访问，且对每个被弹出顶点 u 的每个邻点 v，要么扫描时 v 尚未访问并被挂到以 u 为父结点的生成森林中，要么 v 已访问且只能等于 parent[u]。因此图中的每一条无向边都恰好属于以下两类之一：生成森林中的父子边，或同一条父子边从子方回看父方；不存在任何连接非父子关系的边。于是 V 与全部边构成若干棵树，边数为 n−c（c 为连通分量数），不可能含环。由逆否命题，若图含环则算法必定返回 true。")
add_para("此外，每个顶点最多被标记 visited 一次、最多入栈和出栈各一次，邻接数组有限，故算法不会陷入死循环。需要说明的是，上述结论依赖无向简单图前提：arrayWGraph::insertEdge 拒绝自环，重复插入只更新权值，因此不存在自环和重边可能造成的长度 2 环，父结点判断不会漏报。若扩展为多重图，应改为记录入栈边编号而非仅记录父顶点。")
add_para("**复杂度分析。** 外层循环遍历 n 个顶点，每个顶点只启动一次搜索；内层每个顶点弹出一次并调用 iterator(u) 扫描其整个邻接数组，所有扫描代价之和为 ∑deg(u)=2e；压栈、比较 parent、访问标记均为 O(1)，退出时释放迭代器亦为 O(1)。因此总时间 O(n+e)，与图的存储规模同阶，已经是判环问题必须读入全部邻接信息意义下的线性最优。辅助空间方面，visited 与 parent 各 O(n)，显式栈最多同时存放 O(n) 个顶点，迭代器对象常数空间，故额外空间 O(n)；若把输入图本身计入则总计 O(n+e)。有序邻接数组只影响建图时插删与查边的单次代价，不改变扫描全部邻接的线性总时间。")

heading("1.3.4 应用数据流与命令行接口", 3)
add_para("应用输入为 TSPLIB 风格的文本算例，头部声明 NAME、TYPE（TSP 或 CVRP）、DIMENSION、EDGE_WEIGHT_TYPE，随后给出 NODE_COORD_SECTION；CVRP 还需 CAPACITY、VEHICLES、DEMAND_SECTION 与 DEPOT_SECTION。load_instance 逐行解析并校验类型、数量、坐标与需求等合法性；对 TSP 要求 n≥2，对 CVRP 检查每名客户需求不超过容量并核实总需求。随后程序按 EUC_2D 规则把每对点的欧氏距离四舍五入为 long long，存入 (n+1)×(n+1) 矩阵供构图使用。build_graph 对每一对 i<j 构造 weightedEdge<long long> 并调用唯一的 insertEdge 入口，自动在 arrayWGraph<long long> 的两个邻接数组中建立对称弧，得到含 n(n−1)/2 条无向边的完全图。")
add_para("命令行共四个子命令：info 读入算例并打印图的顶点数、边数、度数校验、样例边及 CVRP 的容量信息；tsp 可显式指定 dp、brute、nn、2opt 四种算法之一，若省略则 n≤20 用精确 DP、n>20 回退 2-opt；vrp 执行 Clarke–Wright 加逐路线 2-opt 并输出每条路径与独立校验结果；cycle 从边表文件（每行一对顶点编号）构建 arrayGraph 并直接调用 graph::cycle()。表 4 给出主要接口。")
caption("表 4  routeopt 命令行接口与输出", before=3, after=3)
table(["命令", "算法 / 对象", "主要输出"], [
    ["routeopt info --input file", "load_instance + build_graph", "类型、n、e、度数和=2e、样例边、CVRP 容量信息"],
    ["routeopt tsp --input f --algo dp", "Held–Karp 状态压缩 DP", "最优路线、总里程、独立重算、耗时、精确标记"],
    ["routeopt tsp --input f --algo brute", "全排列枚举 (n≤10)", "最优路线与总里程，用于小规模对照"],
    ["routeopt tsp --input f --algo nn / 2opt", "最近邻 / 最近邻+2-opt", "启发路线、总里程、耗时，明确标注不保证最优"],
    ["routeopt vrp --input f", "Clarke–Wright + 2-opt", "各车载重与里程、使用车辆数、总里程、可行性"],
    ["routeopt cycle --input f", "arrayGraph + graph::cycle()", "顶点数、边数、是否包含环"],
], widths=[5.4, 4.2, 6.0], size=8.5, align_center_cols=[0])

heading("1.4 研究结果并讨论", 2)
heading("1.4.1 构建与测试结果", 3)
add_para("项目在 Windows + MSYS2 UCRT64 环境下使用 CMake 配置、Ninja 构建 Release 版本，在源码目录执行 cmake --build build --clean-first 可完整重编译出主程序 routeopt.exe 与三个独立测试可执行文件，编译过程无错误。执行 ctest --test-dir build --output-on-failure，test_graph、test_tsp、test_vrp 三组测试全部通过（3/3，约 0.10 s）。各组覆盖的关键内容与结果汇总于表 5。")
caption("表 5  自动测试覆盖与实测结果", before=4, after=3)
table(["测试组", "测试内容", "结果"], [
    ["test_graph", "无权/加权图构造、插边、重复更新、删边、迭代器升序、越界与自环异常、删除不存在的边为幂等空操作", "全部断言通过"],
    ["test_graph", "手造路径、星形、树、三角形、带尾链环、不连通含环分量、空图/单点；随机 300 个种子对照并查集（无权与加权各一次）", "全部一致，all OK"],
    ["test_tsp", "square4 读取与构图（K4=6 边）；DP=全排列=40；2-opt 不增路线长度且保持排列合法", "全部通过"],
    ["test_tsp", "40 组随机实例 n=4..8：DP==全排列最优，NN≥DP，DP≤2-opt≤NN；n=7 直接调用 2-opt 改进非增", "全部通过"],
    ["test_tsp", "demo8：DP=74，NN=81，2-opt=75，DP 与 brute 最优值一致", "全部通过"],
    ["test_vrp", "demo6 读取、capacity=10、vehicles=3、需求正确；输出 3 条路线总里程 106，独立校验通过", "全部通过"],
    ["test_vrp", "校验器拒绝重复客户、超容量等非法解；随机 30 组容量可行实例输出均 feasible 且独立代价一致", "全部通过"],
], widths=[2.1, 10.6, 2.9], size=8.4, align_center_cols=[0, 2])
add_para("与并查集的随机对拍尤其能说明判环实现的可靠性：对每个种子随机确定顶点数 n∈[1,9]，打乱全部候选无序点对后取前 m 条边建图，同时用并查集逐条合并；若某条边两端已属于同一集合，则并查集预期存在环。测试同时检查边数、无权 arrayGraph 与带随机权的 arrayWGraph 的 cycle() 返回值，300 个种子全部一致。TSP 的 40 组随机对拍覆盖不同顶点数与不同整数坐标，DP 与枚举两条完全独立的算法给出相同最优值，说明状态定义、边界初始化与路径闭合处理正确。")

heading("1.4.2 演示结果与对比分析", 3)
add_para("图 3 是 routeopt 在一次真实运行中的终端输出摘录。对 8 个顶点的 tsp_demo8，Held–Karp 得到精确最优路线 1→7→6→5→4→8→3→2→1，总里程 74，与全排列枚举结果相同；最近邻得到里程 81，经 2-opt 改进为 75；vrp_demo6 给出三条可行路线、总里程 106；cycle_example.txt 被判为有环。程序对每条 TSP 路线还用独立的 tour_length 重新累加并打印“独立重算”值，防止输出与代价函数不一致。")
figure("cli_demo.png", 12.0, "图 3  routeopt 命令行真实运行输出（Release 构建）")
caption("表 6  demo8 上四种 TSP 算法的解质量与耗时对比", before=3, after=3)
table(["算法", "类型", "总里程", "相对最优差值", "一次运行耗时 / ms"], [
    ["Held–Karp DP", "精确", "74", "0（最优）", "0.0246"],
    ["全排列枚举", "精确", "74", "0（最优）", "0.3395"],
    ["最近邻 NN", "启发式", "81", "+7（+9.46%）", "0.0012"],
    ["最近邻 + 2-opt", "启发式", "75", "+1（+1.35%）", "0.0061"],
], widths=[3.8, 1.9, 2.0, 3.2, 4.2], size=8.9, align_center_cols=[0, 1, 2, 3, 4])
add_para("表 6 中耗时来自终端一次运行输出（不同运行会有毫秒级以下的小幅波动），里程为确定性整数结果。可以看到：在全排列与 DP 都精确的前提下，Held–Karp 在 n=8 时比枚举全部 7!=5040 个排列快约一个数量级，体现了动态规划消除重叠子问题的威力；NN 耗时极短但解比最优长 7 个单位，相对误差约 9.46%，说明贪心局部最近并不等于全局最短。2-opt 只用了很少时间就把 NN 的 81 改进为 75，相对最优误差降到约 1.35%，并且路线长度单调不增。不过 75≠74，说明 2-opt 只能到达局部最优；想保证全局最优仍需精确算法。图 4 直观画出了两条回路：左侧最优解没有交叉，右侧 NN 解在几何上出现明显交叉且次序更差。")
figure("tsp_routes.png", 15.2, "图 4  demo8 的 Held–Karp 最优回路（左，74）与最近邻回路（右，81）")
add_para("对 vrp_demo6，仓库为顶点 1，五个客户 2..6 坐标排成两行三列的点阵，每个客户需求均为 4，容量 Q=10，故一辆车最多服务两个客户，至少需要 3 辆车。程序输出车辆 1 路线 1→2→5→1，载重 8/10、里程 34；车辆 2 路线 1→3→6→1，载重 8/10、里程 52；车辆 3 路线 1→4→1，载重 4/10、里程 20；使用车辆 3/3，总里程 106，独立可行性校验通过。结果如表 7 与图 5。该结果说明节约法能够在满足容量约束的同时自动决定客户分组与访问顺序；但需再次强调，它是启发式可行解，本项目没有对 demo6 穷举全部 CVRP 方案，因此不能把 106 宣称为全局最优。")
caption("表 7  vrp_demo6 的 CVRP 求解结果（Q=10，各客户需求 4）", before=3, after=3)
table(["车辆", "配送路线（闭合）", "载重 / 容量", "路线里程", "可行性"], [
    ["车 1", "1 → 2 → 5 → 1", "8 / 10", "34", "可行"],
    ["车 2", "1 → 3 → 6 → 1", "8 / 10", "52", "可行"],
    ["车 3", "1 → 4 → 1", "4 / 10", "20", "可行"],
    ["合计", "5 个客户全部服务一次", "20 / 30", "106", "3/3 辆，校验通过"],
], widths=[1.9, 4.6, 2.7, 2.4, 4.0], size=8.9, align_center_cols=[0, 1, 2, 3, 4])
figure("vrp_routes.png", 14.9, "图 5  vrp_demo6 的三条容量可行配送路线与车辆指标")

heading("1.4.3 规模—耗时实验与复杂度讨论", 3)
add_para("为观察 Held–Karp 精确 DP 的指数增长，在 Release 构建、同一台计算机上对不同顶点数 n 的随机整数坐标实例运行 dp 算法，计时使用 steady_clock 毫秒。表 8 与图 6 给出实测记录。n 从 10 增加到 20，规模仅翻倍，耗时却由 0.18 ms 增至约 523.56 ms，增长约 2900 倍；每增加 2 个顶点耗时约为原来的 4.7～5.2 倍。理论上 m=n−1 时状态数 m·2^(m−1) 随 n 指数增长，转移总数约 m(m−1)2^(m−2)，因此耗时呈指数上升完全符合 O(n²·2^n) 分析。")
caption("表 8  Held–Karp 精确 DP 的规模—耗时实测（g++ 15.2 Release）", before=3, after=3)
table(["顶点数 n", "客户数 m=n−1", "实测耗时 / ms", "相对上一档（n−2）倍率"], [
    ["10", "9", "0.18", "—"],
    ["12", "11", "0.87", "约 4.83×"],
    ["14", "13", "4.29", "约 4.93×"],
    ["16", "15", "22.43", "约 5.23×"],
    ["18", "17", "106.15", "约 4.73×"],
    ["20", "19", "523.56", "约 4.93×"],
], widths=[3.0, 3.4, 3.8, 5.0], size=8.9, align_center_cols=[0, 1, 2, 3])
figure("heldkarp_growth.png", 13.8, "图 6  Held–Karp 耗时的对数坐标折线：近似直线的上升对应指数增长")
add_para("空间方面，m=n−1 时 dp 数组共有 (n−1)2^(n−1) 个 long long。n=20 时为 19×524288≈9.96M 个元素，约 79.7 MB；par 数组同尺寸但类型为 signed char，约 9.96 MB；两者合计约 90 MB，再计入距离矩阵与临时变量。这说明状态压缩 DP 虽然把 O(n!) 降到 O(n²2^n)，仍然以指数级内存为代价，n≤20 的保护上限是工程上必要的安全阀，超过后应改用启发式、分支定界或近似算法。")
add_para("相对地，最近邻每步线性扫描未访问点，只需保存已访问标记与一条路线，时间约 O(n²) 次距离探测，在 n=8 时仅约 0.001 ms；2-opt 每轮双重循环检查 O(n²) 个片段，对每个可行交换可在 O(1) 时间用边界差判断，迭代若干轮直到局部最优，所用内存仅为路线本身。若严格计入本项目在有序邻接数组上 getWeight 的 O(log deg) 二分代价，启发式每次距离查询还带一个对数因子；但在完全图上 log n 增长缓慢，总体上从指数级降到多项式级是决定性的。需要改进时的方向包括多起点随机重启、Or-opt/3-opt、模拟退火或遗传算法等，它们仍属于启发式，不能给出全局最优证明。")
add_para("对 CVRP，节约法需生成约 (n−1)(n−2)/2 个客户对的节约值并排序，构造与排序约 O(n² log n) 级别；随后按节约值降序合并，单次合并需扫描/拼接当前路线，逐路线 2-opt 再做局部改进，在小规模输入上响应迅速。其近似质量依赖距离结构与容量松紧，通常可配合 swap/relocate 等跨路线邻域进一步提升，但可能与容量约束交互复杂，应在后续工作中加入更充分的基准比较。")

heading("1.4.4 讨论：实现体会、设计优点、局限与改进方向", 3)
add_para("**（1）实现中遇到的问题与处理。** 第一，无向边在 adj[u] 与 adj[v] 各保存一份，起初容易把邻接记录的个数当成边数；本项目把“逻辑边数 e”与“物理弧记录数 2e”严格区分，只有 putArc 返回“新建”时 e 才加一，重复插入仅改权值，并专门断言 ∑deg(v)=2e。第二，图类的 noEdge 默认值是 T()，对 long long 即 0，但配送算例允许两个坐标重合的客户，其合法距离就是 0；若沿用默认哨兵会把真实零权边当成不存在，因此应用构图时显式传入 −1 哨兵，并只用 getWeight 的布尔返回值判断边是否存在。第三，Windows 下窄字符串路径按本地代码页解释，项目所在的含中文目录无法用普通 ifstream(path) 打开；实例读取层先用 MultiByteToWideChar 把 UTF‑8 路径转为宽字符再交给 std::filesystem::path，主程序同时设置 UTF‑8 控制台编码，从而保证中文路径与中文输出正常。第四，节约法合并路线时必须同时检查 i、j 都是各自路线的端点并处理路线翻转；最初思路若只按客户对拼接，可能把客户从路线中间截断或让载重超限，最终以端点判定、翻转对齐、合并前容量检查三步解决，并用完全独立的 validate_vrp 对每个结果复核，而不是只相信构造过程自报“可行”。")
add_para("**（2）设计优点。** 第一，图的抽象与实现分离彻底：graph<T> 保持教材接口，bfs/dfs/connected/cycle 只依赖迭代器，同一份判环代码同时服务 arrayGraph 与 arrayWGraph<T>，arrayGraph 通过继承 arrayWGraph<bool> 几乎零重复实现。第二，应用没有把图类写成摆设：从算例构造完全加权无向图开始，距离存取、路线代价、可行性检验都走自实现图类接口，并针对零距离合法边选择 −1 哨兵。第三，验证意识较强：判环有并查集随机对拍、TSP 有全排列对拍、VRP 有独立校验，且每次输出都重新累加路线长度，使“能运行”建立在可检验证据上。第四，界面清晰标注精确与启发式，计时结果和范围边界如实说明。")
add_para("**（3）已知局限。** 按抽签范围，本项目只实现了无向分支，arrayDigraph、arrayWDigraph 及有向图定制 DFS 未实现；graph::cycle() 只返回布尔值，不输出具体环路或环上顶点，也不直接给出所有环。判环依赖简单图前提，自环被禁止、重边只更新权值；若允许多重边，两条平行边构成的长度 2 环会被父结点规则漏判，需要改用边编号或删边计数。性能上，有序 vector 的插删在最坏情况下为 O(deg)，星形图中心点每次操作可能搬移 O(n) 个元素；相比 CSR 其遍历常数稍大，但换来动态接口，属于有意折中。")
add_para("应用层同样存在需要诚实指出的边界：① 精确算法仅适合小规模，DP 上限 n=20、全排列上限 n=10，更大规模依赖无最优保证的启发式；② 2-opt 只从最近邻一个初始解出发，可能陷入局部最优，测试虽显示 demo8 只差 1 单位，但不能推广为总是接近最优；③ CVRP 目前只强制每条路线容量不超 Q，输入中的 VEHICLES 字段用于输出“使用车辆数/声明车辆数”并在超出时给出提示，并未作为硬约束禁止解使用更多车辆，因此若题目要求固定车队规模，还需把车辆上限纳入可行性判定并设计相应构造/修复策略；④ CVRP 只测试了一个演示算例与随机可行性，缺少与精确 CVRP 的小规模最优性对照及更大规模多实例统计，节约法解质量尚不能定量保证；⑤ 距离模型为对称整数欧氏距离，未支持非对称单行道、时间窗、多仓库、载重行驶里程变化等更贴近现实的约束。")
add_para("**（4）改进方向。** 数据结构方面可在同一 graph<T> 接口下补齐 arrayDigraph 与 arrayWDigraph，定制 DFS 增加颜色、时间戳、边分类与拓扑序；为判环增加输出任意一个环、基于 DFS 回溯路径的环恢复，并比较基于并查集/度数剥离等离线算法。TSP 方面可实现多起点 2-opt、Or-opt、3-opt 或 LKH 风格候选集搜索，并引入最小生成树下界等评估启发式 gap；也可在 n 稍大时以分支定界求精确。CVRP 方面建议首先把车辆数上限纳入硬约束，并对极小规模使用穷举或动态规划验证启发式质量；加入 relocation、swap、2-opt* 等跨路线邻域及模拟退火；最后在公开 TSPLIB/CVRPLIB 基准上批量评测。工程方面可增加 JSON/CSV 输出、路线 SVG 可视化与一键 benchmark 脚本。")
add_para("综上，本项目在保持课程数据结构要求的前提下完成了从抽象类设计、邻接数组实现、判环证明到物流路径优化应用的完整链路。实验既验证了小规模精确算法的正确性与代价，也展示了启发式方法“快而不一定最优”的本质；这种对正确性、复杂度与适用边界的量化认识，比单纯写出一个能输出路线的程序更具学习价值。")

# ============================================================
# CONCLUSION
# ============================================================
heading("结 论", 1)
add_para("本文围绕教材第 16 章邻接数组图类设计与无向图判环任务，完成了物流配送路径优化系统 routeopt 的初步实现、测试与实验分析。主要结论如下：")
add_para("（1）以每顶点一条按邻点编号升序排列的动态数组表示邻接数组，在空间 O(n+e)、遍历 O(deg) 的基础上保留了 O(deg) 的动态插删能力；arrayWGraph<T> 完整实现了教材 graph<T> 的 12 个接口及异常、重复插边、无向对称、简单图等语义，arrayGraph 通过继承 arrayWGraph<bool> 复用了绝大部分代码。")
add_para("（2）在基类 graph<T> 中用显式栈迭代 DFS 实现的 cycle() 仅依赖公有迭代器，可处理非连通图，借助 visited 与 parent 正确区分树边回退与非树边。两方向证明表明其返回真当且仅当简单无向图含环；时间 O(n+e)、额外空间 O(n)。300 组随机图与并查集判定逐一一致，手造环/树/森林用例全部通过。")
add_para("（3）物流应用把 TSP 与带容量约束 CVRP 统一建模在 arrayWGraph<long long> 完全加权无向图上。Held–Karp 在 demo8 上取得精确最优 74，与全排列一致，40 组随机小规模对拍完全一致；最近邻得 81，经 2-opt 改进为 75，说明启发式快但有质量代价。CVRP 节约法加逐路线 2-opt 在 demo6 上给出总里程 106 的三条容量可行路线并通过独立校验。")
add_para("（4）规模实验表明 Held–Karp 在 n=10 到 20 之间耗时由 0.18 ms 增至约 523.56 ms，符合 O(n²·2^n) 指数趋势且 n=20 时主要数组约占 90 MB；因此精确算法与小规模启发式应分工使用。当前系统仅完成无向分支，CVRP 车辆数硬上限、精确质量对照与更丰富的局部搜索是后续改进重点。")

# ============================================================
# REFERENCES
# ============================================================
heading("参 考 文 献", 1)
refs = [
    "[1] Sartaj Sahni. 数据结构、算法与应用——C++ 语言描述（原书第 2 版）[M]. 王立柱, 等译. 北京: 机械工业出版社, 2012：第 16 章 图.",
    "[2] Cormen T H, Leiserson C E, Rivest R L, et al. Introduction to Algorithms (4th ed.)[M]. MIT Press, 2022：Chapters 20 and 24.",
    "[3] Held M, Karp R M. A dynamic programming approach to sequencing problems[J]. Journal of the Society for Industrial and Applied Mathematics, 1962, 10(1): 196–210.",
    "[4] Croes G A. A method for solving traveling-salesman problems[J]. Operations Research, 1958, 6(6): 791–812.",
    "[5] Clarke G, Wright J W. Scheduling of vehicles from a central depot to a number of delivery points[J]. Operations Research, 1964, 12(4): 568–581.",
    "[6] Reinelt G. TSPLIB—A Traveling Salesman Problem Library[J]. ORSA Journal on Computing, 1991, 3(4): 376–384.",
    "[7] 严蔚敏, 吴伟民. 数据结构（C 语言版）[M]. 北京: 清华大学出版社：图的存储结构、深度优先搜索与生成树.",
]
for ref in refs:
    p = doc.add_paragraph(style="Normal")
    p.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    p.paragraph_format.left_indent = Pt(21); p.paragraph_format.first_line_indent = Pt(-21)
    p.paragraph_format.line_spacing = 1.3; p.paragraph_format.space_after = Pt(2)
    r = p.add_run(ref); set_run_font(r, CN_BODY, LATIN_BODY, 9.6, False, DARK)

# ============================================================
# APPENDIX
# ============================================================
_appendix = heading("附录 A  小组工作量及成绩表自查", 1)
_appendix.paragraph_format.page_break_before = True
add_para("说明：按课程讨论课说明书模板附上自查表。提交前由各成员根据实际分工如实填写姓名、所做工作、自评成绩并签字确认；汇报人由课堂抽签决定。", indent=True)
t = doc.add_table(rows=1, cols=4)
t.style = "Table Grid"
t.alignment = WD_TABLE_ALIGNMENT.CENTER
for i, h in enumerate(["姓名", "所做的工作", "成绩", "签字确认"]):
    c = t.rows[0].cells[i]
    shade_cell(c, "0F2A43")
    p = c.paragraphs[0]; p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = p.add_run(h); set_run_font(r, CN_HEAD, LATIN_HEAD, 10, True, RGBColor(255, 255, 255))
for i in range(4):
    row = t.add_row().cells
    row[0].text = " " * 8; row[1].text = " " * 22; row[2].text = " " * 8; row[3].text = " " * 8
    for c in row:
        p = c.paragraphs[0]; p.paragraph_format.space_before = Pt(5); p.paragraph_format.space_after = Pt(5)
for row in t.rows:
    for i, w in enumerate([2.4, 7.0, 2.2, 3.0]):
        row.cells[i].width = Cm(w)
add_para("注：表中“成绩”“签字确认”两栏留空，由教师在打印的纸质版上评定并手写签名，电子版不代填、不代签；贡献比例可按实际投入填写（例如参考分工 30% / 25% / 25% / 20%）。", size=9.3, color=GRAY, indent=False)

heading("附录 B  文件清单与复现实验命令", 1)
add_para("项目位于 Logistics-Route-Optimization-System 目录。与本报告的图表和实测直接对应的文件包括：include/graph.h、arrayWGraph.h、arrayGraph.h、edge.h、vertexIterator.h（图类）；include/route/instance.hpp、tsp.hpp、vrp.hpp（应用算法）；src/main.cpp（命令行）；tests/test_graph.cpp、test_tsp.cpp、test_vrp.cpp（自动测试）；instances/ 下四个示例；README.md（设计与实测说明）；tools/make_report_figures.py 与 tools/build_report.py（图表与本报告生成脚本）；deliverables/report_assets/ 下为报告插图和原始终端输出记录。")
add_para("在项目根目录执行以下命令可复现构建、测试与报告中的主要结果：")
code_block("cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release\ncmake --build build --clean-first\nctest --test-dir build --output-on-failure\n\n./build/routeopt.exe info  --input instances/tsp_demo8.tsp\n./build/routeopt.exe tsp   --input instances/tsp_demo8.tsp --algo dp\n./build/routeopt.exe tsp   --input instances/tsp_demo8.tsp --algo brute\n./build/routeopt.exe tsp   --input instances/tsp_demo8.tsp --algo nn\n./build/routeopt.exe tsp   --input instances/tsp_demo8.tsp --algo 2opt\n./build/routeopt.exe vrp   --input instances/vrp_demo6.vrp\n./build/routeopt.exe cycle --input instances/cycle_example.txt", 8.6)
add_para("说明：报告正文、表 6、表 7 与图 3—图 5 的命令行数值来自本机 Release 构建的实际运行；表 8 与图 6 的规模—耗时数据取自项目 README 记录的同环境 g++ 15.2 Release 实测。绝对耗时受 CPU、负载与系统影响会轻微波动，但解的总里程、路线与可行性是确定性的。报告所有示例算例均为项目自拟的公开小型演示数据（坐标、需求为人工构造），不代表任何真实企业数据。", size=9.8, color=GRAY)

# Appendix C: full source listings of the graph data-structure core.
_code_app = heading("附录 C  核心图类源代码", 1)
_code_app.paragraph_format.page_break_before = True
add_para("为便于评阅时把正文的算法、复杂度与实现逐行对应，下面给出提交版本中图数据结构核心的完整源代码（与仓库 include 目录一致，未删节）。graph.h 包含教材规定的 12 个纯虚接口、表示无关的 bfs/dfs/connected 以及新增的 graph<T>::cycle()；arrayWGraph.h 为加权无向图的邻接数组实现；arrayGraph.h 为复用布尔权的无权无向图实现。应用层 instance.hpp、tsp.hpp、vrp.hpp 与 src/main.cpp 的完整源码随项目仓库提交。", size=10.0)

def add_source_listing(label, relpath, new_page=False):
    p = doc.add_paragraph(style="Normal")
    p.alignment = WD_ALIGN_PARAGRAPH.LEFT
    p.paragraph_format.space_before = Pt(4 if not new_page else 0)
    p.paragraph_format.space_after = Pt(3)
    p.paragraph_format.keep_with_next = True
    if new_page:
        p.paragraph_format.page_break_before = True
    rr = p.add_run(label)
    set_run_font(rr, CN_HEAD, LATIN_HEAD, 10.5, True, TEAL)
    src = open(os.path.join(ROOT, relpath), "r", encoding="utf-8").read().replace("\t", "    ").rstrip()
    cp = code_block(src, 7.18)
    cp.paragraph_format.keep_together = False
    cp.paragraph_format.line_spacing = 1.0
    cp.paragraph_format.left_indent = Cm(0.1)
    cp.paragraph_format.right_indent = Cm(0.0)
    cp.paragraph_format.space_before = Pt(2)
    cp.paragraph_format.space_after = Pt(4)

add_source_listing("C.1  include/graph.h —— 抽象基类、表示无关算法与环检测", "include/graph.h")
add_source_listing("C.2  include/arrayWGraph.h —— 加权无向图的邻接数组实现", "include/arrayWGraph.h", new_page=True)
add_source_listing("C.3  include/arrayGraph.h —— 无权无向图对布尔权实现的复用", "include/arrayGraph.h", new_page=False)

doc.save(OUT)
print("saved", OUT)
