# -*- coding: utf-8 -*-
"""生成《基于STM32F103C8T6的两轮自平衡巡检小车》课设答辩PPT草稿（运动控制部分）。

运行：
    python _make_defense_ppt.py

生成文件：
    基于STM32F103C8T6的两轮自平衡巡检小车_答辩PPT草稿.pptx
"""

import os

from lxml import etree
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.dml import MSO_LINE_DASH_STYLE
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt


ROOT = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(ROOT, "基于STM32F103C8T6的两轮自平衡巡检小车_答辩PPT草稿.pptx")

FONT = "Microsoft YaHei"

NAVY = RGBColor(0x0B, 0x1F, 0x3A)
DEEP = RGBColor(0x12, 0x2B, 0x45)
INK = RGBColor(0x1F, 0x2D, 0x3D)
BODY = RGBColor(0x3B, 0x4A, 0x5C)
MUTED = RGBColor(0x6B, 0x7A, 0x8C)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
BG = RGBColor(0xF7, 0xF9, 0xFC)
LIGHT = RGBColor(0xF3, 0xF7, 0xFB)
LINE = RGBColor(0xD9, 0xE2, 0xEC)
TEAL = RGBColor(0x0E, 0x94, 0x94)
TEAL2 = RGBColor(0x18, 0xA9, 0xA9)
LIGHT_TEAL = RGBColor(0xE5, 0xF5, 0xF4)
BLUE = RGBColor(0x2F, 0x6F, 0xB5)
LIGHT_BLUE = RGBColor(0xEA, 0xF2, 0xFB)
ORANGE = RGBColor(0xD9, 0x7A, 0x2A)
LIGHT_ORANGE = RGBColor(0xFD, 0xF1, 0xE5)
RED = RGBColor(0xB8, 0x35, 0x2B)
LIGHT_RED = RGBColor(0xFB, 0xEA, 0xE8)

TOTAL = 21


def rgb_font(run, size=14, color=INK, bold=False, font=FONT, italic=False):
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.italic = italic
    run.font.color.rgb = color
    run.font.name = font

    rPr = run._r.get_or_add_rPr()
    ea = rPr.find(qn("a:ea"))
    if ea is None:
        ea = rPr.makeelement(qn("a:ea"), {})
        rPr.insert_element_before(
            ea, "a:cs", "a:sym", "a:hlinkClick", "a:hlinkMouseOver", "a:rtl", "a:extLst"
        )
    ea.set("typeface", font)

    cs = rPr.find(qn("a:cs"))
    if cs is None:
        cs = rPr.makeelement(qn("a:cs"), {})
        rPr.insert_element_before(
            cs, "a:sym", "a:hlinkClick", "a:hlinkMouseOver", "a:rtl", "a:extLst"
        )
    cs.set("typeface", font)


def add_text(
    slide,
    x,
    y,
    w,
    h,
    text,
    size=14,
    color=INK,
    bold=False,
    align=PP_ALIGN.LEFT,
    anchor=MSO_ANCHOR.TOP,
    line_spacing=1.12,
    margin=0.0,
):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = box.text_frame
    tf.clear()
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = Inches(margin)
    tf.vertical_anchor = anchor

    lines = text.split("\n")
    for i, line in enumerate(lines):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = align
        p.line_spacing = line_spacing
        r = p.add_run()
        r.text = line
        rgb_font(r, size=size, color=color, bold=bold)
    return box


def add_bullets(
    slide,
    x,
    y,
    w,
    h,
    items,
    size=14,
    color=BODY,
    lead_color=INK,
    bullet_color=TEAL,
    space_after=6,
    line_spacing=1.12,
):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = box.text_frame
    tf.clear()
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = MSO_ANCHOR.TOP

    for i, item in enumerate(items):
        if isinstance(item, tuple):
            lead, detail = item
        else:
            lead, detail = "", item
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = PP_ALIGN.LEFT
        p.space_after = Pt(space_after)
        p.line_spacing = line_spacing
        pPr = p._p.get_or_add_pPr()
        pPr.set("marL", str(int(Inches(0.26))))
        pPr.set("indent", str(-int(Inches(0.26))))

        r = p.add_run()
        r.text = "•  "
        rgb_font(r, size=size, color=bullet_color, bold=True)
        if lead:
            r = p.add_run()
            r.text = lead
            rgb_font(r, size=size, color=lead_color, bold=True)
        if detail:
            r = p.add_run()
            r.text = detail
            rgb_font(r, size=size, color=color, bold=False)
    return box


def add_rect(
    slide,
    x,
    y,
    w,
    h,
    fill=WHITE,
    line=LINE,
    line_width=0.8,
    radius=0.06,
    shape=MSO_SHAPE.ROUNDED_RECTANGLE,
    dash=None,
):
    shp = slide.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    if fill is None:
        shp.fill.background()
    else:
        shp.fill.solid()
        shp.fill.fore_color.rgb = fill
    if line is None:
        shp.line.fill.background()
    else:
        shp.line.color.rgb = line
        shp.line.width = Pt(line_width)
        if dash is not None:
            shp.line.dash_style = dash
    shp.shadow.inherit = False
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        try:
            shp.adjustments[0] = radius
        except Exception:
            pass
    return shp


def add_chip(slide, x, y, w, h, text, fill=TEAL, color=WHITE, size=10.5, bold=True):
    shp = add_rect(
        slide, x, y, w, h, fill=fill, line=None, radius=0.5,
        shape=MSO_SHAPE.ROUNDED_RECTANGLE,
    )
    tf = shp.text_frame
    tf.clear()
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = text
    rgb_font(r, size=size, color=color, bold=bold)
    return shp


def add_card_text(slide, x, y, w, h, title, body, accent=TEAL, fill=WHITE,
                  title_size=15, body_size=12.5, body_spacing=1.12):
    add_rect(slide, x, y, w, h, fill=fill, line=LINE, line_width=0.8, radius=0.06)
    add_rect(slide, x, y + 0.12, 0.055, h - 0.24, fill=accent, line=None,
             shape=MSO_SHAPE.RECTANGLE)
    add_text(slide, x + 0.24, y + 0.12, w - 0.38, 0.34, title, size=title_size,
             color=NAVY, bold=True, line_spacing=1.0)
    add_text(slide, x + 0.24, y + 0.53, w - 0.38, h - 0.62, body, size=body_size,
             color=BODY, line_spacing=body_spacing)


def add_hep_pillar(slide, x, y, w, h, letter, title, body, accent, fill):
    """H/E/P 三要素卡片：圆形字母徽标 + 标题 + 两行说明。"""
    add_rect(slide, x, y, w, h, fill=fill, line=accent, line_width=0.8, radius=0.06)
    badge = add_rect(slide, x + 0.18, y + 0.19, 0.60, 0.60, fill=accent, line=None,
                     shape=MSO_SHAPE.OVAL)
    tf = badge.text_frame
    tf.clear()
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = letter
    rgb_font(r, size=20.5, color=WHITE, bold=True)
    add_text(slide, x + 1.00, y + 0.17, w - 1.16, 0.34, title, size=13.5,
             color=NAVY, bold=True, line_spacing=1.0)
    add_text(slide, x + 0.22, y + 0.87, w - 0.40, h - 0.93, body, size=10.7,
             color=BODY, line_spacing=1.08)


def add_flow_step(slide, x, y, w, h, title, body, fill=WHITE, edge=LINE):
    """流程小方块：上行标题、下行说明。"""
    add_rect(slide, x, y, w, h, fill=fill, line=edge, line_width=0.8, radius=0.06)
    add_text(slide, x + 0.12, y + 0.09, w - 0.24, 0.26, title, size=10.8,
             color=NAVY, bold=True, line_spacing=1.0)
    add_text(slide, x + 0.12, y + 0.39, w - 0.24, h - 0.43, body, size=9.2,
             color=BODY, line_spacing=1.0)


def add_image_placeholder(slide, x, y, w, h, caption, label="图片预留"):
    shp = add_rect(
        slide, x, y, w, h, fill=LIGHT, line=RGBColor(0xA8, 0xB8, 0xC8),
        line_width=1.15, radius=0.04, dash=MSO_LINE_DASH_STYLE.DASH,
    )
    tf = shp.text_frame
    tf.clear()
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = Inches(0.18)
    tf.margin_top = tf.margin_bottom = Inches(0.18)
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = label
    rgb_font(r, size=15, color=NAVY, bold=True)
    p2 = tf.add_paragraph()
    p2.alignment = PP_ALIGN.CENTER
    p2.space_before = Pt(5)
    r = p2.add_run()
    r.text = caption
    rgb_font(r, size=10.5, color=MUTED)

    tag = add_rect(
        slide, x + 0.14, y + 0.14, 0.78, 0.26, fill=TEAL, line=None,
        radius=0.35, shape=MSO_SHAPE.ROUNDED_RECTANGLE,
    )
    tag_tf = tag.text_frame
    tag_tf.clear()
    tag_tf.margin_left = tag_tf.margin_right = 0
    tag_tf.margin_top = tag_tf.margin_bottom = 0
    tag_tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    tp = tag_tf.paragraphs[0]
    tp.alignment = PP_ALIGN.CENTER
    tr = tp.add_run()
    tr.text = "IMAGE"
    rgb_font(tr, size=8, color=WHITE, bold=True)
    return shp


def add_arrow(slide, x, y, w=0.28, h=0.22, color=TEAL):
    shp = add_rect(slide, x, y, w, h, fill=color, line=None,
                   shape=MSO_SHAPE.RIGHT_ARROW)
    return shp


def add_up_arrow(slide, x, y, w=0.24, h=0.46, color=TEAL2):
    return add_rect(slide, x, y, w, h, fill=color, line=None,
                    shape=MSO_SHAPE.UP_ARROW)


def new_slide(prs, bg=WHITE):
    slide = prs.slides.add_slide(prs.slide_layouts[6])
    slide.background.fill.solid()
    slide.background.fill.fore_color.rgb = bg
    return slide


def add_footer(slide, idx, total=TOTAL):
    add_rect(slide, 0.55, 7.0, 12.25, 0.012, fill=LINE, line=None,
             shape=MSO_SHAPE.RECTANGLE)
    add_text(slide, 0.55, 7.1, 7.4, 0.2, "基于 STM32F103C8T6 的两轮自平衡巡检小车",
             size=8.5, color=MUTED, line_spacing=1.0)
    add_text(slide, 11.55, 7.1, 1.25, 0.2, "%02d / %02d" % (idx, total),
             size=8.5, color=MUTED, align=PP_ALIGN.RIGHT, line_spacing=1.0)


def add_content_slide(prs, idx, section, title):
    slide = new_slide(prs, WHITE)
    add_text(slide, 0.55, 0.27, 11.0, 0.25, section, size=10.5, color=TEAL, bold=True,
             line_spacing=1.0)
    add_text(slide, 0.55, 0.55, 12.2, 0.62, title, size=24, color=NAVY, bold=True,
             line_spacing=1.0)
    add_rect(slide, 0.55, 1.24, 1.15, 0.05, fill=TEAL, line=None,
             shape=MSO_SHAPE.RECTANGLE)
    add_rect(slide, 1.78, 1.255, 11.0, 0.018, fill=LINE, line=None,
             shape=MSO_SHAPE.RECTANGLE)
    add_footer(slide, idx)
    return slide


def add_table(slide, x, y, w, h, col_widths, rows, header_fill=NAVY,
              font_size=12, header_size=12.5, row_heights=None):
    table_shape = slide.shapes.add_table(
        len(rows), len(rows[0]), Inches(x), Inches(y), Inches(w), Inches(h)
    )
    table = table_shape.table
    for i, cw in enumerate(col_widths):
        table.columns[i].width = Inches(cw)
    if row_heights:
        for i, rh in enumerate(row_heights):
            table.rows[i].height = Inches(rh)
    for ri, row in enumerate(rows):
        for ci, text in enumerate(row):
            cell = table.cell(ri, ci)
            cell.margin_left = cell.margin_right = Inches(0.08)
            cell.margin_top = cell.margin_bottom = Inches(0.04)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
            cell.fill.solid()
            if ri == 0:
                cell.fill.fore_color.rgb = header_fill
            else:
                cell.fill.fore_color.rgb = WHITE if ri % 2 else LIGHT
            tf = cell.text_frame
            tf.clear()
            tf.word_wrap = True
            p = tf.paragraphs[0]
            p.alignment = PP_ALIGN.LEFT
            if ri == 0:
                p.alignment = PP_ALIGN.CENTER
            p.line_spacing = 1.0
            r = p.add_run()
            r.text = text
            rgb_font(
                r,
                size=header_size if ri == 0 else font_size,
                color=WHITE if ri == 0 else INK,
                bold=(ri == 0 or ci == 0),
            )
    return table_shape


def add_notes(slide, text):
    slide.notes_slide.notes_text_frame.text = text


prs = Presentation()
prs.slide_width = Inches(13.333)
prs.slide_height = Inches(7.5)

# ---------------------------------------------------------------------------
# 01 封面
# ---------------------------------------------------------------------------
slide = new_slide(prs, NAVY)
# 装饰圆与线
add_rect(slide, 9.3, -1.5, 5.7, 5.7, fill=None, line=RGBColor(0x20, 0x4D, 0x6B),
         line_width=1.2, shape=MSO_SHAPE.OVAL)
add_rect(slide, 10.7, 2.4, 4.7, 4.7, fill=None, line=RGBColor(0x1A, 0x40, 0x5A),
         line_width=0.9, shape=MSO_SHAPE.OVAL)
add_rect(slide, 11.55, 4.1, 0.34, 0.34, fill=TEAL2, line=None, shape=MSO_SHAPE.OVAL)
add_rect(slide, 0.78, 1.31, 0.95, 0.055, fill=TEAL2, line=None,
         shape=MSO_SHAPE.RECTANGLE)

add_chip(slide, 0.78, 0.78, 3.4, 0.33,
         "课程设计答辩 · 运动控制部分", fill=RGBColor(0x12, 0x3A, 0x5A),
         color=RGBColor(0xB8, 0xD8, 0xEA), size=10.5)
add_chip(slide, 11.55, 0.78, 1.0, 0.31, "草稿 v0.1",
         fill=RGBColor(0x12, 0x3A, 0x5A), color=RGBColor(0x9F, 0xC3, 0xDD), size=9.5)

add_text(slide, 0.78, 1.58, 11.4, 1.55,
         "基于STM32F103C8T6的\n两轮自平衡巡检小车",
         size=35, color=WHITE, bold=True, line_spacing=1.05)
add_text(slide, 0.80, 3.45, 8.6, 0.55,
         "—— 从电机参数辨识到四环串级控制",
         size=16.5, color=RGBColor(0x9F, 0xC3, 0xDD), line_spacing=1.0)
add_rect(slide, 0.80, 4.35, 3.0, 0.035, fill=TEAL2, line=None,
         shape=MSO_SHAPE.RECTANGLE)
add_text(slide, 0.80, 4.72, 8.0, 0.32,
         "汇报人：____________      指导教师：____________",
         size=12.5, color=RGBColor(0xC8, 0xD8, 0xE6), line_spacing=1.0)
add_text(slide, 0.80, 5.16, 5.0, 0.28, "2026 年 12 月",
         size=11.5, color=RGBColor(0x8F, 0xAD, 0xC4), line_spacing=1.0)
add_notes(slide, "开场：本次答辩围绕两轮自平衡巡检小车的运动控制部分展开，"
                 "通信与巡检功能已预留页面，后续补充。")

# ---------------------------------------------------------------------------
# 02 目录
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 2, "汇报提纲", "本次答辩重点：运动控制部分")
outline_items = [
    ("01", "选题理由", "工业巡检需求、狭小空间场景与平台价值", False),
    ("02", "硬件选型", "主控、驱动、电流采样、姿态与显示", False),
    ("03", "运动控制核心算法", "参数测量、电流环、四环串级、转向/位置环、HEP 法", True),
    ("04", "通信与巡检功能", "本次预留，后续补充通信与巡检数据链", False),
]
card_positions = [(0.55, 1.55), (6.75, 1.55), (0.55, 3.95), (6.75, 3.95)]
for (num, title, desc, highlight), (x, y) in zip(outline_items, card_positions):
    fill = LIGHT_TEAL if highlight else WHITE
    edge = TEAL if highlight else LINE
    add_rect(slide, x, y, 5.92, 2.05, fill=fill, line=edge,
             line_width=1.2 if highlight else 0.8, radius=0.06)
    add_text(slide, x + 0.28, y + 0.28, 1.0, 0.65, num, size=31, color=TEAL,
             bold=True, line_spacing=1.0)
    add_text(slide, x + 1.22, y + 0.30, 4.35, 0.42, title, size=18, color=NAVY,
             bold=True, line_spacing=1.0)
    add_text(slide, x + 1.22, y + 0.88, 4.35, 0.82, desc, size=12.5, color=BODY,
             line_spacing=1.15)
    if highlight:
        add_chip(slide, x + 4.35, y + 0.26, 1.15, 0.28, "本次重点",
                 fill=TEAL, color=WHITE, size=9)

add_text(slide, 0.55, 6.38, 12.2, 0.32,
         "汇报顺序：01 → 02 → 03 → 04  ｜  本次完整展开 01—03，04 仅作预留",
         size=11, color=MUTED, line_spacing=1.0)
add_notes(slide, "说明汇报结构：重点在第三部分；通信与巡检功能只留框架，"
                 "后续补齐，不作为本次答辩重点。")

# ---------------------------------------------------------------------------
# 03 选题理由
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 3, "一、选题理由", "为什么做一台两轮自平衡巡检小车？")
reason_cards = [
    ("需求牵引", "工业现场设备密集、巡检重复性高；人工巡检效率低、易漏检，"
                 "需要可远程部署的低成本移动平台。"),
    ("场景适配", "管廊、机柜间、产线设备下方等狭小空间，人员进入困难；"
                 "两轮结构体积小、转弯半径小，更适合灵活穿行。"),
    ("平台价值", "结构简单、成本可控，便于加装激光雷达、环境传感器与通信模块，"
                 "可从“运动平台”扩展为“巡检终端”。"),
    ("课设目标", "先完成运动控制闭环，做到“站得稳、走得准、测得准”，"
                 "再接入通信与巡检功能。"),
]
for i, (title, body) in enumerate(reason_cards):
    col = i % 2
    row = i // 2
    x = 0.55 + col * 3.75
    y = 1.55 + row * 2.55
    add_card_text(slide, x, y, 3.55, 2.28, title, body,
                  accent=TEAL if i % 2 == 0 else BLUE,
                  title_size=15.5, body_size=12.2)
add_image_placeholder(slide, 8.25, 1.55, 4.55, 4.83,
                      "建议内容：工业巡检场景 / 管廊、机柜间等狭小空间")
add_text(slide, 8.25, 6.48, 4.55, 0.28,
         "图片预留：后续补充实拍或示意图", size=10, color=MUTED, line_spacing=1.0)
add_notes(slide, "选题理由分四点：需求、场景、平台价值、本次课设目标。"
                 "这里强调不是单纯做平衡车，而是面向工业巡检的移动平台。")

# ---------------------------------------------------------------------------
# 04 系统总体方案
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 4, "系统总体方案", "运动控制闭环：感知 → 决策 → 执行")
chain = [
    ("速度环", "PI", LIGHT_BLUE, BLUE),
    ("角度环", "P", LIGHT_BLUE, BLUE),
    ("角速度环", "PI", LIGHT_TEAL, TEAL),
    ("电流环", "PI", LIGHT_TEAL, TEAL),
    ("TB6612", "驱动", RGBColor(0xE9, 0xEE, 0xF6), NAVY),
    ("电机", "两轮", RGBColor(0xE9, 0xEE, 0xF6), NAVY),
]
bx, by, bw, bh, gap = 0.55, 1.78, 1.55, 0.72, 0.34
for i, (t1, t2, fill, edge) in enumerate(chain):
    x = bx + i * (bw + gap)
    shp = add_rect(slide, x, by, bw, bh, fill=fill, line=edge, line_width=1.0,
                   radius=0.08)
    tf = shp.text_frame
    tf.clear()
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = t1
    rgb_font(r, size=12.5, color=NAVY, bold=True)
    p2 = tf.add_paragraph()
    p2.alignment = PP_ALIGN.CENTER
    r = p2.add_run()
    r.text = t2
    rgb_font(r, size=10.5, color=TEAL if i in (2, 3) else MUTED, bold=True)
    if i < len(chain) - 1:
        add_arrow(slide, x + bw + 0.04, by + 0.25, 0.26, 0.22, color=TEAL2)

add_text(slide, 0.55, 2.62, 12.2, 0.28,
         "串级控制链（由外环到内环）：外环给角度/速度目标，电流环保证力矩快速跟踪",
         size=10.5, color=MUTED, line_spacing=1.0)
add_text(slide, 0.55, 3.05, 4.0, 0.28, "反馈通道", size=11, color=TEAL, bold=True,
         line_spacing=1.0)

feedbacks = [
    (0.55, 3.55, 3.65, "转速反馈", "HEP 无感测速（HFI/EMF/PLL）",
     "→ 速度环", LIGHT_BLUE, BLUE),
    (4.40, 3.55, 4.35, "姿态反馈", "LSM6DS3：俯仰角 + 俯仰角速度",
     "→ 角度环 / 角速度环", LIGHT_TEAL, TEAL),
    (8.95, 3.55, 3.85, "电流反馈", "INA240 ×2 + 一阶 RC（τ=100 µs）",
     "→ 电流环", LIGHT_TEAL, TEAL),
]
for x, y, w, title, body, arrow_text, fill, edge in feedbacks:
    add_rect(slide, x, y, w, 1.2, fill=fill, line=edge, line_width=0.8, radius=0.06)
    add_text(slide, x + 0.18, y + 0.12, w - 0.3, 0.28, "↑  " + title,
             size=12.5, color=NAVY, bold=True, line_spacing=1.0)
    add_text(slide, x + 0.18, y + 0.47, w - 0.3, 0.30, body,
             size=11, color=BODY, line_spacing=1.05)
    add_text(slide, x + 0.18, y + 0.82, w - 0.3, 0.24, arrow_text,
             size=9.5, color=edge, bold=True, line_spacing=1.0)

support = [
    (0.55, 2.95, "电源", "MP1584EN DCDC 降压", LIGHT, LINE, NAVY),
    (3.65, 2.95, "显示", "0.96 寸 OLED", LIGHT, LINE, NAVY),
    (6.75, 2.95, "调试", "串口示波 / 上位机", LIGHT, LINE, NAVY),
    (9.85, 2.95, "通信与巡检（预留）", "后续补充：接口 / 协议 / 数据链", LIGHT, TEAL, TEAL),
]
for x, y, title, body, fill, edge, txt in support:
    add_rect(slide, x, 5.08, 2.95, 1.05, fill=fill, line=edge,
             line_width=1.0 if edge == TEAL else 0.8, radius=0.06,
             dash=MSO_LINE_DASH_STYLE.DASH if edge == TEAL else None)
    add_text(slide, x + 0.15, 5.17, 2.65, 0.26, title, size=11, color=txt,
             bold=True, line_spacing=1.0)
    add_text(slide, x + 0.15, 5.46, 2.65, 0.42, body, size=9.5, color=BODY,
             line_spacing=1.0)

add_text(slide, 0.55, 6.42, 12.2, 0.25,
         "控制节拍：电流环 20 kHz ｜ 姿态 / 角速度 1 kHz ｜ 速度环 50 ms ｜ HEP 低速 500 Hz 注入",
         size=10, color=MUTED, line_spacing=1.0)
add_notes(slide, "先给整体架构：感知层是 IMU、电流采样、测速；执行层是电流环、驱动、电机；"
                 "通信与巡检用虚线框表示，本次不展开。")

# ---------------------------------------------------------------------------
# 05 硬件选型总览
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 5, "二、硬件选型", "硬件选型：围绕实时性、抗干扰与可调试性")
rows = [
    ["模块", "选型", "关键作用 / 选型关注点"],
    ["电源", "MP1584EN DCDC 降压模块", "宽输入、较高效率；为控制与驱动提供稳定电源"],
    ["主控", "STM32F103C8T6", "72 MHz，定时器 / ADC / DMA 丰富；支撑 20 kHz 电流环"],
    ["驱动", "TB6612FNG", "双 H 桥、PWM 控制、外围简单；两轮独立驱动"],
    ["电流采样", "自制 INA240 两路采样板 + RC τ=100 µs", "双向电流、PWM 抑制；用于两路电流闭环"],
    ["姿态", "LSM6DS3", "6 轴、SPI、低噪声；1 kHz 姿态 / 角速度采集"],
    ["显示", "0.96 寸 OLED", "现场显示电压 / 电流 / 转速 / 倾角，便于调参"],
]
add_table(slide, 0.55, 1.58, 8.75, 4.7,
          [1.25, 2.55, 4.95], rows,
          font_size=11.5, header_size=12,
          row_heights=[0.52, 0.68, 0.68, 0.68, 0.68, 0.68, 0.68])
add_image_placeholder(slide, 9.55, 1.58, 3.3, 4.7,
                      "建议内容：硬件连接图 / 整车布置图")
add_text(slide, 0.55, 6.52, 8.75, 0.25,
         "本次重点说明：INA240 电流采样板、LSM6DS3 姿态传感器",
         size=10.5, color=TEAL, bold=True, line_spacing=1.0)
add_notes(slide, "先过一遍硬件清单，具体展开 INA240 和 LSM6DS3。"
                 "其余器件按功能带过即可。")

# ---------------------------------------------------------------------------
# 06 INA240
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 6, "二、硬件选型", "电流采样：INA240 + 一阶 RC 滤波（τ=100 µs）")
add_text(slide, 0.55, 1.55, 6.8, 0.3, "为什么选 INA240", size=14, color=TEAL, bold=True,
         line_spacing=1.0)
add_bullets(slide, 0.55, 1.95, 6.9, 2.45, [
    ("双向电流检测：", "支持电枢正 / 反向电流，适配正反转与制动工况。"),
    ("PWM 抑制 + 宽共模：", "在 20 kHz 开关噪声下提取有效电流，适合电机采样。"),
    ("低失调 / 低增益误差：", "小电流与动态电流均保持精度，利于电流环稳定。"),
    ("两路独立：", "左、右轮各一套电流环，便于分别整定与保护。"),
], size=13.2, space_after=5)
add_text(slide, 0.55, 3.92, 6.8, 0.3, "为什么加 RC 滤波", size=14, color=TEAL, bold=True,
         line_spacing=1.0)
add_bullets(slide, 0.55, 4.32, 6.9, 1.95, [
    ("一阶 RC：", "τ = R·C = 100 µs，fc ≈ 1.6 kHz；抑制 PWM 开关尖峰与电流纹波。"),
    ("自制采样板：", "缩短模拟走线、靠近驱动布局，降低寄生与干扰。"),
    ("同步采样：", "配合 PWM 中点触发（TIM3_TRGO），避开开关沿。"),
], size=13, space_after=4)
add_image_placeholder(slide, 7.95, 1.55, 4.85, 3.95,
                      "建议内容：INA240 采样板原理图 / 实物图 / 采样波形")
callout = add_rect(slide, 7.95, 5.72, 4.85, 0.78, fill=LIGHT_TEAL, line=TEAL,
                   line_width=0.9, radius=0.06)
add_text(slide, 8.15, 5.83, 4.45, 0.28, "τ = R·C = 100 µs   →   fc ≈ 1.6 kHz",
         size=14.5, color=NAVY, bold=True, line_spacing=1.0)
add_text(slide, 8.15, 6.14, 4.45, 0.24, "在噪声抑制与响应速度之间折中",
         size=10.5, color=BODY, line_spacing=1.0)
add_notes(slide, "INA240 选型理由：电流环依赖采样质量；PWM 抑制、宽共模、低失调、双向。"
                 "RC 滤波：100us 截止约 1.6kHz；自制板减少走线干扰；与 PWM 中点同步采样配合。")

# ---------------------------------------------------------------------------
# 07 LSM6DS3
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 7, "二、硬件选型", "姿态感知：LSM6DS3 六轴 IMU")
add_bullets(slide, 0.55, 1.58, 7.0, 4.4, [
    ("平衡控制需求：", "需要俯仰角与俯仰角速度；角速度环采样率高，对噪声和延迟敏感。"),
    ("六轴集成：", "3 轴加速度计 + 3 轴陀螺仪，同时提供角度与角速度信息。"),
    ("SPI 读取：", "1 kHz 同步采集；一次突发读 12 字节约 11.6 µs（9 MHz），占用 CPU 少。"),
    ("低噪声 / 数字滤波：", "配合零偏校准与姿态解算，适合电机 PWM 干扰环境。"),
    ("体积与安装：", "体积小、功耗低，便于布置在车体顶部，减少转动惯量影响。"),
], size=13.8, space_after=7)
add_rect(slide, 0.55, 5.82, 7.0, 0.72, fill=LIGHT_ORANGE, line=RGBColor(0xE9, 0xC0, 0x91),
         line_width=0.8, radius=0.06)
add_text(slide, 0.75, 5.96, 6.6, 0.45,
         "陀螺仪噪声是后续校正环节设计的重点之一 → 滞后校正",
         size=11.5, color=RGBColor(0x8A, 0x4B, 0x17), bold=True, line_spacing=1.0)
add_image_placeholder(slide, 8.0, 1.55, 4.8, 4.95,
                      "建议内容：LSM6DS3 模块 / 安装位置 / 姿态解算波形")
add_notes(slide, "LSM6DS3 选型理由：六轴、SPI、低噪声、1kHz 读取开销小。"
                 "陀螺仪噪声会引到后面超前/滞后校正，提前埋一个伏笔。")

# ---------------------------------------------------------------------------
# 08 硬件实物
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 8, "二、硬件选型", "硬件平台实物（图片预留）")
photo_specs = [
    (0.55, 1.55, "整车俯视图（待补）"),
    (6.75, 1.55, "主控 + 驱动 + 电源（待补）"),
    (0.55, 4.05, "两路 INA240 电流采样板（待补）"),
    (6.75, 4.05, "IMU / OLED 安装细节（待补）"),
]
for x, y, caption in photo_specs:
    add_image_placeholder(slide, x, y, 5.85, 2.22,
                          "建议内容：" + caption)
add_text(slide, 0.55, 6.42, 12.25, 0.28,
         "建议补拍：整车侧视、接线细节、OLED 调试界面；照片补齐后替换本页占位框。",
         size=10.5, color=MUTED, line_spacing=1.0)
add_notes(slide, "本页专门留给实物照片，后续直接替换图片即可。")

# ---------------------------------------------------------------------------
# 09 电机参数测量
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 9, "三、运动控制核心算法", "电机参数测量：为电流环与 HEP 测速建模")
params = [
    ("电枢电阻 R", "堵转 / 注入电流测 U–I 关系；本方案用 500 Hz 高频注入 + 2 ms RL 最小二乘在线估计",
     "电流环增益、反电动势计算"),
    ("电枢电感 L", "堵转阶跃电流响应：τe = L/R；也可用 RL 最小二乘拟合",
     "电流环带宽、前馈 / 观测器"),
    ("反电动势系数 Ce", "已知转速下 E = (U − I·R)，Ce = E/n；左右轮分别标定",
     "反电动势测速"),
]
for i, (title, body, use) in enumerate(params):
    y = 1.55 + i * 1.48
    add_card_text(slide, 0.55, y, 6.15, 1.32, title, body + "\n用途：" + use,
                  accent=TEAL if i != 1 else BLUE, title_size=14, body_size=11.2)
add_rect(slide, 0.55, 6.02, 6.15, 0.62, fill=LIGHT_ORANGE,
         line=RGBColor(0xE9, 0xC0, 0x91), line_width=0.8, radius=0.06)
add_text(slide, 0.75, 6.13, 5.8, 0.42,
         "R 温漂大、对换向敏感 → 在线修正；Ce 温漂小，工况下可视为常数。",
         size=10.5, color=RGBColor(0x8A, 0x4B, 0x17), bold=True, line_spacing=1.0)

rows = [
    ["参数", "左轮", "右轮"],
    ["R / Ω", "2.65", "2.82"],
    ["L / mH", "≈ 2.17", "≈ 2.26"],
    ["τe / µs", "≈ 820", "≈ 803"],
    ["Ce / mV·(rpm·转子)⁻¹", "≈ 1.04", "≈ 1.07"],
]
add_text(slide, 7.0, 1.55, 5.8, 0.28, "当前样机参数（固件宏）", size=11, color=TEAL,
         bold=True, line_spacing=1.0)
add_table(slide, 7.0, 1.9, 5.75, 2.25, [2.05, 1.85, 1.85], rows,
          font_size=11.5, header_size=11.5,
          row_heights=[0.45, 0.45, 0.45, 0.45, 0.45])
add_image_placeholder(slide, 7.0, 4.35, 5.75, 2.3,
                      "建议内容：电流阶跃响应 / RL 拟合波形 / 参数测量记录")
add_notes(slide, "参数测量讲三件事：测什么、怎么测、用在哪。"
                 "右侧是当前固件里的样机参数，可按实际测量结果替换。")

# ---------------------------------------------------------------------------
# 10 电流环
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 10, "三、运动控制核心算法", "控制律升级：先加入电流环，让力矩可控")
add_card_text(slide, 0.55, 1.55, 3.45, 1.55, "无电流环",
              "外环输出直接给 PWM / 电压；电流随反电动势、电感、电源电压变化，"
              "启动 / 堵转 / 换向时易出现电流冲击。",
              accent=ORANGE, fill=LIGHT_ORANGE, title_size=14.5, body_size=11.5)
add_card_text(slide, 4.18, 1.55, 3.45, 1.55, "加入电流环（本方案）",
              "外环输出电流指令；20 kHz 电流环 PI + 反电动势前馈，"
              "力矩可控、电流可限幅。",
              accent=TEAL, fill=LIGHT_TEAL, title_size=14.5, body_size=11.5)
add_bullets(slide, 0.55, 3.45, 7.1, 2.6, [
    ("抑制冲击：", "限制启动、堵转、换向电流，降低过流烧毁风险。"),
    ("简化外环：", "电流环带宽高，外环可近似把电机看作“可控力矩源”。"),
    ("硬件复用：", "500 Hz 注入与 20 kHz 电流环共用同一套采样与驱动。"),
    ("调试友好：", "电流指令与实际电流可直接观测，便于定位问题。"),
], size=13.3, space_after=7)
add_image_placeholder(slide, 8.0, 1.55, 4.8, 4.25,
                      "建议内容：电流阶跃响应 / 20 kHz 电流波形 / 限流效果")
for i, (txt, col) in enumerate([("20 kHz 电流环", TEAL), ("50 µs 控制周期", BLUE),
                                ("500 Hz 注入", TEAL)]):
    add_chip(slide, 8.0 + i * 1.62, 6.08, 1.48, 0.36, txt, fill=col, color=WHITE, size=9.5)
add_notes(slide, "这一页解释为什么加电流环：把力矩变成可控量，限制冲击，降低过流风险；"
                 "同时为后面四环架构做铺垫。")

# ---------------------------------------------------------------------------
# 11 参数整定难点
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 11, "三、运动控制核心算法", "参数整定难点：多了一个原点极点")
add_card_text(slide, 0.55, 1.55, 5.8, 1.55, "电压 → 转速：惯性环节",
              "Gω,u(s) = K / (T·s + 1)\n相位滞后有限，调节相对温和",
              accent=BLUE, fill=LIGHT_BLUE, title_size=14.5, body_size=12)
add_card_text(slide, 6.45, 1.55, 5.8, 1.55, "电流 → 转速：积分环节",
              "Gω,i(s) = Kt / (J·s)\n原点处多一个极点：额外 −90° 相位，相位裕度更紧张",
              accent=ORANGE, fill=LIGHT_ORANGE, title_size=14.5, body_size=11.5)
add_bullets(slide, 0.55, 3.5, 6.9, 2.85, [
    ("对象变化：", "电流环闭合后，外环看到的对象从惯性环节变为积分环节。"),
    ("窗口变窄：", "速度环 / 角度环要同时兼顾静摩擦、惯性与相位裕度。"),
    ("矛盾突出：", "增益高易振荡、放大噪声；增益低又难以克服静摩擦。"),
], size=13.5, space_after=8)
add_rect(slide, 0.55, 6.05, 6.9, 0.58, fill=LIGHT_TEAL, line=TEAL,
         line_width=0.9, radius=0.06)
add_text(slide, 0.75, 6.16, 6.5, 0.34,
         "核心挑战：在静摩擦与原点极点之间，找到可用的相位裕度窗口",
         size=11, color=NAVY, bold=True, line_spacing=1.0)
add_image_placeholder(slide, 8.0, 3.5, 4.8, 3.13,
                      "建议内容：开环 / 闭环 Bode 图或阶跃响应对比")
add_notes(slide, "这是新架构的核心难点：电流→转速多了一个原点极点，外环整定窗口变窄。"
                 "为下一页三环方案的问题做铺垫。")

# ---------------------------------------------------------------------------
# 12 三环方案及弃用
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 12, "三、运动控制核心算法", "初步方案：速度 PI — 角度 PD — 电流 PI")
add_text(slide, 0.55, 1.55, 7.3, 0.28,
         "实测现象与问题", size=13, color=TEAL, bold=True, line_spacing=1.0)
three_cards = [
    ("Kp 偏小", "小角度下力矩不足以克服静摩擦；等到力矩足够时倾角已较大，"
                "角度环来不及纠正。"),
    ("Kp 偏大", "小角度力矩够，但运动状态下力矩过大；倾角变化剧烈，"
                "引发俯仰角前后振荡甚至失稳。"),
    ("Kd 调节", "难以提供足够阻尼，同时会放大陀螺仪噪声。"),
]
for i, (title, body) in enumerate(three_cards):
    y = 1.95 + i * 1.35
    add_card_text(slide, 0.55, y, 7.15, 1.2, title, body,
                  accent=ORANGE if i == 0 else (RED if i == 1 else BLUE),
                  fill=LIGHT_RED if i == 1 else WHITE,
                  title_size=14, body_size=11.5)
add_rect(slide, 0.55, 6.02, 7.15, 0.62, fill=LIGHT_ORANGE,
         line=RGBColor(0xE9, 0xC0, 0x91), line_width=0.8, radius=0.06)
add_text(slide, 0.75, 6.12, 6.8, 0.4,
         "结论：三环串级架构被较早弃用；问题不在单个参数，而在结构缺少高带宽角速度内环。",
         size=10.2, color=RGBColor(0x8A, 0x4B, 0x17), bold=True, line_spacing=1.0)
add_image_placeholder(slide, 8.0, 1.55, 4.8, 4.1,
                      "建议内容：三环调试波形 / 倾角—电流响应")
add_chip(slide, 8.0, 5.78, 2.4, 0.36, "弃用 → 四环方案", fill=ORANGE, color=WHITE, size=10)
add_notes(slide, "按 Kp 小、Kp 大、Kd 三个角度讲三环为什么难调；"
                 "强调是结构性问题，所以弃用，转向四环。")

# ---------------------------------------------------------------------------
# 13 四环串级
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 13, "三、运动控制核心算法",
                          "四环串级：速度 PI — 角度 P — 角速度 PI — 电流 PI")
chain4 = [
    ("速度环", "PI", LIGHT_BLUE, BLUE),
    ("角度环", "P", LIGHT_BLUE, BLUE),
    ("角速度环", "PI", LIGHT_TEAL, TEAL),
    ("电流环", "PI", LIGHT_TEAL, TEAL),
    ("电机", "两轮", RGBColor(0xE9, 0xEE, 0xF6), NAVY),
]
bx, by, bw, bh, gap = 0.55, 1.62, 2.05, 0.76, 0.35
for i, (t1, t2, fill, edge) in enumerate(chain4):
    x = bx + i * (bw + gap)
    shp = add_rect(slide, x, by, bw, bh, fill=fill, line=edge, line_width=1.1,
                   radius=0.08)
    tf = shp.text_frame
    tf.clear()
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = t1
    rgb_font(r, size=14, color=NAVY, bold=True)
    p2 = tf.add_paragraph()
    p2.alignment = PP_ALIGN.CENTER
    r = p2.add_run()
    r.text = t2
    rgb_font(r, size=10.5, color=TEAL if i in (2, 3) else MUTED, bold=True)
    if i < len(chain4) - 1:
        add_arrow(slide, x + bw + 0.05, by + 0.27, 0.25, 0.22, color=TEAL2)

add_text(slide, 0.55, 2.52, 12.2, 0.28,
         "在外环之间加入高采样率角速度环，直接控制车体俯仰角速度",
         size=10.5, color=MUTED, line_spacing=1.0)
add_bullets(slide, 0.55, 3.05, 7.15, 2.85, [
    ("更直接的阻尼：", "角速度环直接读取陀螺仪，提供更快、更可控的俯仰阻尼。"),
    ("避免角度微分：", "角度环保留 P，阻尼交给角速度 PI，降低噪声放大。"),
    ("无校正器验证：", "四环下车体能稳定直立；但机械特性偏软，抗水平冲击能力不足。"),
    ("转向环 / 位置环：", "转向环 1ms 偏航角速度 PI，位置环 50ms PD，详见专页。"),
], size=13.2, space_after=7)
add_image_placeholder(slide, 8.0, 3.05, 4.8, 3.35,
                      "建议内容：四环阶跃响应 / 抗扰波形 / 倾角曲线")
add_notes(slide, "四环是在速度、角度、电流之间插入角速度环比，角度 P 只提供刚度，"
                 "角速度 PI 提供阻尼；没有校正器也能站，但抗扰能力还不够，引出下一页。")

# ---------------------------------------------------------------------------
# 14 超前 + 滞后
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 14, "三、运动控制核心算法",
                          "超前 + 滞后复合校正：提高相位裕度，抑制陀螺仪噪声")
add_card_text(slide, 0.55, 1.55, 3.55, 1.85, "无校正器时",
              "可稳定直立，但机械特性偏软；水平方向冲击下姿态恢复慢、抗扰能力不足。",
              accent=ORANGE, fill=LIGHT_ORANGE, title_size=14, body_size=11.2)
add_card_text(slide, 4.28, 1.55, 3.55, 1.85, "超前校正",
              "提高中频段相位裕度，加快响应，增强对冲击的抑制能力。",
              accent=TEAL, fill=LIGHT_TEAL, title_size=14, body_size=11.2)
add_card_text(slide, 0.55, 3.62, 3.55, 1.85, "滞后校正",
              "压低高频增益，抑制陀螺仪噪声，避免噪声被环路放大。",
              accent=BLUE, fill=LIGHT_BLUE, title_size=14, body_size=11.2)
add_card_text(slide, 4.28, 3.62, 3.55, 1.85, "复合校正结果",
              "引入校正环节后，车体抗干扰能力显著增强。",
              accent=TEAL, fill=LIGHT_TEAL, title_size=14, body_size=11.2)
add_rect(slide, 0.55, 5.82, 7.28, 0.72, fill=LIGHT, line=LINE, line_width=0.8, radius=0.06)
add_text(slide, 0.75, 5.96, 6.9, 0.4,
         "复合校正 = 超前环节 × 滞后环节：超前给相位裕度，滞后管高频噪声",
         size=11, color=NAVY, bold=True, line_spacing=1.0)
add_image_placeholder(slide, 8.1, 1.55, 4.72, 4.95,
                      "建议内容：校正前后 Bode 图 / 抗扰波形 / 倾角对比")
add_notes(slide, "无校正器能站但不抗打；超前提高相位裕度，滞后抑制陀螺仪噪声，"
                 "两者复合后抗扰能力提升。")

# ---------------------------------------------------------------------------
# 15 转向环
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 15, "三、运动控制核心算法",
                          "转向环：偏航角速度 PI，差动电流控制转向")
yaw_chain = [
    ("YawRef", "右摇杆 ±120°/s", LIGHT_BLUE, BLUE),
    ("偏航 PI", "1 ms", LIGHT_TEAL, TEAL),
    ("差动 ΔI", "±600 mA", LIGHT_TEAL, TEAL),
    ("左右轮", "L+ΔI / R−ΔI", RGBColor(0xE9, 0xEE, 0xF6), NAVY),
]
bx, by, bw, bh, gap = 0.55, 1.55, 2.55, 0.72, 0.40
for i, (t1, t2, fill, edge) in enumerate(yaw_chain):
    x = bx + i * (bw + gap)
    shp = add_rect(slide, x, by, bw, bh, fill=fill, line=edge, line_width=1.1,
                   radius=0.08)
    tf = shp.text_frame
    tf.clear()
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = t1
    rgb_font(r, size=12.5, color=NAVY, bold=True)
    p2 = tf.add_paragraph()
    p2.alignment = PP_ALIGN.CENTER
    r = p2.add_run()
    r.text = t2
    rgb_font(r, size=10.5, color=TEAL if i in (1, 2) else MUTED, bold=True)
    if i < len(yaw_chain) - 1:
        add_arrow(slide, x + bw + 0.07, by + 0.25, 0.26, 0.22, color=TEAL2)

add_rect(slide, 0.55, 2.45, 11.9, 0.55, fill=LIGHT_TEAL, line=TEAL,
         line_width=0.8, radius=0.06)
add_text(slide, 0.75, 2.55, 11.5, 0.3,
         "↑ 反馈：GZ 陀螺 → 偏航角速度（0.1°/s，右转为正），1 ms 进环",
         size=11, color=NAVY, bold=True, line_spacing=1.0)
add_text(slide, 0.55, 3.22, 7.0, 0.3, "为什么用陀螺反馈", size=13, color=TEAL,
         bold=True, line_spacing=1.0)
add_bullets(slide, 0.55, 3.58, 7.05, 0.95, [
    ("旧方案：", "50 ms 编码器差速，2.94 rpm/计数、半窗延迟 25 ms，轮子打滑时失真。"),
    ("现方案：", "GZ 陀螺 2 kHz 采样、1 ms 进环、0.00875°/s 分辨率。"),
], size=12.2, space_after=5)
add_text(slide, 0.55, 4.58, 7.0, 0.3, "工程处理", size=13, color=TEAL,
         bold=True, line_spacing=1.0)
add_bullets(slide, 0.55, 4.94, 7.05, 1.65, [
    ("并联解耦：", "ΔI 只改两轮电流之差，不改总推力，与直立环并联合成。"),
    ("限幅：", "ΔI ±600 mA，左右轮合成后再钳 ±1200 mA。"),
    ("调参：", "先 P 后 I、先小后大；本环不加 D，避免放大陀螺噪声。"),
], size=12.2, space_after=5)
add_image_placeholder(slide, 8.0, 3.22, 4.8, 3.18,
                      "建议内容：偏航角速度阶跃响应 / 原地转向波形 / 实车转向测试")
add_text(slide, 0.55, 6.58, 7.0, 0.24,
         "当前参数：tkp = 0.200 mA/(0.1°/s)，tki = 0.002 mA/(0.1°/s)·ms",
         size=9.5, color=MUTED, line_spacing=1.0)
add_notes(slide, "转向环是独立并联的偏航角速度环：目标来自右摇杆，反馈来自 GZ 陀螺，"
                 "输出差动电流 ΔI。它只改差模、不改共模，所以不干扰直立环；"
                 "用陀螺替代编码器差速，把环从 50ms 提到 1ms；输出限幅和积分复位保证安全。")

# ---------------------------------------------------------------------------
# 16 位置环
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 16, "三、运动控制核心算法",
                          "位置环：位置误差 PD，与速度环并联防漂移")
add_rect(slide, 0.55, 1.55, 12.2, 0.78, fill=LIGHT_TEAL, line=TEAL,
         line_width=0.9, radius=0.06)
add_text(slide, 0.75, 1.66, 11.8, 0.3,
         "PosErr_um += (SpdRef − SpdAct) × 170.17 µm（50 ms 一拍，限幅 ±0.5 m）",
         size=12.5, color=NAVY, bold=True, line_spacing=1.0)
add_text(slide, 0.75, 1.98, 11.8, 0.24,
         "目标与实际同源：跟随好时差值趋近 0，位置误差不会随里程无限累积",
         size=9.8, color=BODY, line_spacing=1.0)
add_bullets(slide, 0.55, 2.58, 7.05, 3.35, [
    ("结构：", "位置误差 (mm) → PD (50 ms) → 倾角指令；与速度环输出并联相加，"
               "共用 ±10° 倾角上限。"),
    ("定位：", "只补慢漂移（斜坡滑动、平地漂移），不抢速度环的动态响应。"),
    ("轮速修正：", "IMU 在轮轴上方 8.4 cm；真实车速 = 轮速 + ω·r，"
                  "先补偿俯仰摆动的影响再积分。"),
    ("工程处理：", "误差限幅 ±0.5 m；使能 / 停止 / 倒地 / 切页清零；"
                  "只改倾角指令，不改电流环结构。"),
], size=12.5, space_after=7)
add_rect(slide, 0.55, 6.08, 7.05, 0.52, fill=LIGHT_ORANGE,
         line=RGBColor(0xE9, 0xC0, 0x91), line_width=0.8, radius=0.06)
add_text(slide, 0.75, 6.18, 6.7, 0.3,
         "当前参数：poskp = 0.488、poskd = 0.366（角度 LSB / mm）",
         size=10, color=RGBColor(0x8A, 0x4B, 0x17), bold=True, line_spacing=1.0)
add_image_placeholder(slide, 8.0, 2.58, 4.8, 3.95,
                      "建议内容：位置环框图 / 定点保持测试 / 斜坡滑动抑制对比")
add_notes(slide, "位置环与速度环并联：位置误差由速度误差直接累加而来，PD 输出一个慢速倾角修正，"
                 "再与速度环的倾角指令相加限幅。它不是主平衡环，只用来抑制慢漂移；"
                 "轮速要先做 IMU 俯仰摆动补偿，误差才积得准。")

# ---------------------------------------------------------------------------
# 17 HEP 法：H 高频注入 + E 反电动势 + P 锁相环
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 17, "三、运动控制核心算法",
                          "HEP 法：无编码器两段式测速")

pillars = [
    ("H", "高频注入（HFI）", "500 Hz 方波注入，2 ms 同步窗\n在线辨识电枢电阻 R",
     TEAL, LIGHT_TEAL),
    ("E", "反电动势（EMF）", "瞬时：E = U − I·R − L·di/dt\n平均：E = U − I·R，n = E / Ce",
     BLUE, LIGHT_BLUE),
    ("P", "锁相环（PLL）", "跟踪 6 次换向谐波，I/Q 正交解调\n2 ms 环路，已锁定且幅值有效才输出",
     ORANGE, LIGHT_ORANGE),
]
for i, (letter, title, body, accent, fill) in enumerate(pillars):
    add_hep_pillar(slide, 0.55 + i * 4.14, 1.42, 3.95, 1.36,
                   letter, title, body, accent, fill)

lanes = [
    (2.93, "HE 低速段", "H + E · 0–220 rpm", TEAL, LIGHT_TEAL, [
        ("500 Hz 注入", "±360 CCR · 2 ms 同步窗"),
        ("在线辨识 R", "RC 逆滤波 + 40 点 RL 最小二乘"),
        ("EMF 反推", "2 ms 平均：E = U − I·R"),
        ("低速输出", "1 ms 一阶低通，τ ≈ 7 ms"),
    ]),
    (3.94, "EP 高速段", "E + P · >220 rpm", BLUE, LIGHT_BLUE, [
        ("20 kHz EMF", "RC 逆滤波 + L·di/dt"),
        ("4 点平均", "降采样至 5 kHz"),
        ("正交 PLL", "6 次换向谐波 · 2 ms 环路"),
        ("高速输出", "已锁定且幅值有效才输出"),
    ]),
]
for y, label_title, label_body, accent, light, steps in lanes:
    add_rect(slide, 0.55, y, 1.62, 0.88, fill=light, line=accent,
             line_width=0.9, radius=0.06)
    add_text(slide, 0.68, y + 0.10, 1.38, 0.30, label_title, size=12.6,
             color=NAVY, bold=True, line_spacing=1.0)
    add_text(slide, 0.68, y + 0.47, 1.38, 0.30, label_body, size=9.6,
             color=accent, bold=True, line_spacing=1.0)
    for j, (title, body) in enumerate(steps):
        sx = 2.32 + j * 2.62
        add_flow_step(slide, sx, y, 2.26, 0.88, title, body)
        if j < len(steps) - 1:
            add_arrow(slide, sx + 2.33, y + 0.36, 0.24, 0.16, color=accent)

add_rect(slide, 0.55, 5.12, 12.23, 1.24, fill=LIGHT, line=LINE,
         line_width=0.9, radius=0.06)
add_rect(slide, 0.55, 5.12, 0.06, 1.24, fill=TEAL, line=None,
         shape=MSO_SHAPE.RECTANGLE)
add_text(slide, 0.78, 5.21, 11.6, 0.26, "两段式交接（左右轮独立）", size=12.3,
         color=TEAL, bold=True, line_spacing=1.0)
add_text(slide, 0.78, 5.54, 5.72, 0.65,
         "切换：HF+EMF >220 rpm，且 PLL 有效、PllSpd ≥200 rpm → P 段\n"
         "回退：PLL <200 rpm 或失锁 → HE 段；5 拍（≈50 ms）确认",
         size=10.4, color=BODY, line_spacing=1.14)
add_text(slide, 6.72, 5.54, 5.78, 0.65,
         "注入：HE 段保留该轮 500 Hz 注入，P 段关闭\n"
         "保护：失锁当拍 SenSpd 回退 HF+EMF，不喂假零速",
         size=10.4, color=BODY, line_spacing=1.14)
add_text(slide, 0.55, 6.49, 12.2, 0.28,
         "设计要点：H 把低速 R 估准，E 把反电动势换算成转速，P 把高速段做稳；两段互补覆盖低速至 450 rpm。",
         size=11.1, color=BODY, line_spacing=1.0)
add_notes(slide, "HEP 法把三种手段按速度区间分工：H 是 500 Hz 高频注入，低速时用来在线"
                 "辨识电枢电阻 R；E 是反电动势估算，低速用 2 ms 平均 U/I 和在线 R 得到"
                 " E = U−I·R，高速用 20 kHz 瞬时 E 并补偿 L·di/dt，再按 Ce 换算转速；"
                 "P 是 5 kHz 正交 PLL，跟踪 6 次换向谐波，用于高速段。低速走 HF+EMF，"
                 "高速走 EMF+PLL，两段在 220/200 rpm 处交接，避免低速硬跑 PLL、高速仍依赖"
                 "噪声较大的平均 EMF。")

# ---------------------------------------------------------------------------
# 18 HEP 工程实现
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 18, "三、运动控制核心算法",
                          "HEP 法的工程实现：切换、节拍与保护")
add_text(slide, 0.55, 1.44, 6.0, 0.30, "两段式切换（左右轮独立）", size=13.2,
         color=TEAL, bold=True, line_spacing=1.0)

add_rect(slide, 0.75, 1.96, 2.05, 0.84, fill=LIGHT_TEAL, line=TEAL,
         line_width=0.9, radius=0.06)
add_text(slide, 0.90, 2.05, 1.76, 0.30, "HE 低速段", size=12.5, color=NAVY,
         bold=True, line_spacing=1.0)
add_text(slide, 0.90, 2.39, 1.76, 0.25, "HF+EMF · HfiEn=1", size=9.3,
         color=TEAL, bold=True, line_spacing=1.0)

add_rect(slide, 3.75, 1.96, 2.05, 0.84, fill=LIGHT_BLUE, line=BLUE,
         line_width=0.9, radius=0.06)
add_text(slide, 3.90, 2.05, 1.76, 0.30, "EP 高速段", size=12.5, color=NAVY,
         bold=True, line_spacing=1.0)
add_text(slide, 3.90, 2.39, 1.76, 0.25, "EMF+PLL · HfiEn=0", size=9.3,
         color=BLUE, bold=True, line_spacing=1.0)

add_text(slide, 1.70, 1.72, 3.15, 0.18, ">220 rpm 且 PLL 有效（≥200 rpm）", size=9.0,
         color=TEAL, bold=True, align=PP_ALIGN.CENTER, line_spacing=1.0)
add_rect(slide, 2.88, 2.20, 0.80, 0.15, fill=TEAL, line=None,
         shape=MSO_SHAPE.RIGHT_ARROW)
add_rect(slide, 2.88, 2.72, 0.80, 0.15, fill=ORANGE, line=None,
         shape=MSO_SHAPE.LEFT_ARROW)
add_text(slide, 2.32, 2.88, 3.85, 0.18, "PLL <200 rpm 或失锁", size=9.0,
         color=ORANGE, bold=True, align=PP_ALIGN.CENTER, line_spacing=1.0)
add_text(slide, 1.20, 3.12, 4.40, 0.20, "10 ms 一拍，连续 5 拍确认（≈50 ms）", size=9.4,
         color=MUTED, align=PP_ALIGN.CENTER, line_spacing=1.0)

add_bullets(slide, 0.55, 3.42, 5.95, 2.45, [
    ("失锁当拍：", "SenSpd 立即回退 HF+EMF；模式 5 拍确认后再切回，避免假零速。"),
    ("预启动：", "HF+EMF 达 120 rpm 就喂 20 kHz EMF/PLL，降到 100 rpm 才停。"),
    ("粗估保护：", "PLL 频率偏离宏 R 粗估 0.75–1.35 倍连续 5 个 2 ms 拍，重新播种，防锁错谐波。"),
    ("注入/参数：", "P 段关该轮 500 Hz 注入；低速 E 用在线 R，PLL 粗估用宏 R。"),
], size=10.9, space_after=5, line_spacing=1.08)

add_card_text(slide, 6.72, 1.47, 6.06, 2.38, "节拍分配（TIM1 1 kHz）",
              "20 kHz：EMF 采样 + 电阻窗口\n"
              "5 kHz：PLL 瞬时 EMF\n"
              "2 ms：PLL 环路 / RL 最小二乘后台\n"
              "1 ms：左右轮交替，单轮 2 ms\n"
              "10 ms：两段式切换\n"
              "50 ms：速度环取 SenSpd 反馈\n"
              "100 µs：电流 / EMF 的 RC 逆滤波\n"
              "500 Hz：仅 HE 段注入，P 段关闭",
              accent=TEAL, title_size=14, body_size=10.9)
add_card_text(slide, 6.72, 3.96, 6.06, 2.00, "减负与定点化",
              "12 级整数 CORDIC 鉴相（替代 atan2f）\n"
              "HPF/LPF 只查 Q15 表，运行时无 expf\n"
              "HF+EMF <120 rpm 不启动瞬时 EMF/PLL\n"
              "2 ms 后台跑 RL 最小二乘，避开 20 kHz\n"
              "PLL 环路：25 Hz 自然频率，ζ = 0.8\n"
              "SPD_FILT_SHIFT=3（τ ≈ 7 ms）",
              accent=BLUE, title_size=14, body_size=10.7)

add_rect(slide, 0.55, 6.06, 12.23, 0.80, fill=LIGHT_TEAL, line=TEAL,
         line_width=0.9, radius=0.06)
add_text(slide, 0.78, 6.13, 11.7, 0.24,
         "验证：_verify_07g.py 83 PASS / 0 FAIL；Keil 构建 0 Error / 0 Warning。",
         size=10.4, color=NAVY, bold=True, line_spacing=1.0)
add_text(slide, 0.78, 6.40, 11.7, 0.30,
         "边界：零速无反电动势，需电流积分起步；PLL 依赖 6 次谐波；切换点附近需重新确认 50 ms 速度环 / 位置环参数。",
         size=9.6, color=BODY, line_spacing=1.0)
add_notes(slide, "切换是两轮独立状态机：HF+EMF 超过 220 rpm 且 PLL 已锁定时进 PLL，"
                 "PLL 低于 200 rpm 或失锁回 HF+EMF，10 ms 一拍、连续 5 拍确认；失锁当拍"
                 "先回退输出，避免给速度环假零速。PLL 段关闭该轮 500 Hz 注入，低速段保留；"
                 "120 rpm 预启动、100 rpm 停（20 rpm 迟滞），给 220 rpm 切换留锁定时间。"
                 "07G 把鉴相改为整数 CORDIC、"
                 "截止系数查表，并限制 20 kHz 瞬时 EMF 只在需要时运行；代价是单轮 2 ms、"
                 "左右交替 1 ms、反馈 50 ms，切换点附近参数仍需上板确认。")

# ---------------------------------------------------------------------------
# 19 通信与巡检功能预留
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 19, "四、通信与巡检功能（预留）",
                          "通信与巡检数据链（后续补充）")
reserved = [
    (0.55, 1.55, 3.95, 2.1, "通信接口与协议", "接口类型 / 波特率 / 帧格式\n（后续补充）"),
    (4.7, 1.55, 3.95, 2.1, "上位机 / 云平台", "参数下发 / 状态监控\n（后续补充）"),
    (8.85, 1.55, 3.95, 2.1, "巡检数据链", "环境 / 点云 / 车体状态\n（后续补充）"),
]
for x, y, w, h, title, body in reserved:
    shp = add_rect(slide, x, y, w, h, fill=LIGHT, line=RGBColor(0xA8, 0xB8, 0xC8),
                   line_width=1.1, radius=0.05, dash=MSO_LINE_DASH_STYLE.DASH)
    add_text(slide, x + 0.2, y + 0.2, w - 0.4, 0.34, title, size=14, color=NAVY,
             bold=True, line_spacing=1.0)
    add_text(slide, x + 0.2, y + 0.7, w - 0.4, 0.85, body, size=11.5, color=MUTED,
             line_spacing=1.25)
add_image_placeholder(slide, 0.55, 4.0, 8.25, 2.55,
                      "预留：通信架构框图 / 上位机界面 / 巡检数据流")
add_rect(slide, 9.15, 4.0, 3.65, 2.55, fill=LIGHT_TEAL, line=TEAL,
         line_width=1.0, radius=0.06)
add_text(slide, 9.35, 4.18, 3.25, 0.3, "本页预留", size=13, color=TEAL, bold=True,
         line_spacing=1.0)
add_bullets(slide, 9.35, 4.58, 3.25, 1.75, [
    "通信接口 / 协议 / 帧格式",
    "上位机或云平台",
    "巡检传感器与数据流",
], size=10.5, color=BODY, space_after=4)
add_text(slide, 0.55, 6.72, 12.2, 0.22,
         "受主控算力与整车安装空间限制，本车未配置摄像头，仅采用激光雷达完成环境建图与巡检。",
         size=10, color=MUTED, line_spacing=1.0)
add_notes(slide, "这一页只做预留，后续把通信与巡检部分补进来，"
                 "可以放通信框图、上位机界面和数据流图。"
                 "传感器方案：受主控算力与整车安装空间限制，本车未配置摄像头，"
                 "仅采用激光雷达完成环境建图与巡检。")

# ---------------------------------------------------------------------------
# 20 总结与后续
# ---------------------------------------------------------------------------
slide = add_content_slide(prs, 20, "总结与后续", "阶段总结：先把运动控制做扎实")
add_text(slide, 0.55, 1.55, 6.0, 0.3, "本阶段完成 / 已打通", size=14, color=TEAL,
         bold=True, line_spacing=1.0)
add_bullets(slide, 0.55, 1.98, 5.9, 3.7, [
    ("硬件平台：", "主控、驱动、电源、两路电流采样、姿态与 OLED。"),
    ("参数测量：", "R / L / Ce 与电流环建模，形成可用的样机参数。"),
    ("控制架构：", "电流环 + 四环串级 + 超前 / 滞后复合校正 + 转向 / 位置环。"),
    ("无感测速：", "HEP 法：HFI + EMF/PLL 两段式，无编码器。"),
], size=13.5, space_after=8)
add_text(slide, 6.95, 1.55, 5.8, 0.3, "下一步", size=14, color=TEAL, bold=True,
         line_spacing=1.0)
add_bullets(slide, 6.95, 1.98, 5.8, 3.7, [
    ("通信部分：", "接口 / 协议 / 上位机 / 巡检数据（预留页）。"),
    ("多环联调：", "转向 / 位置环与直立环协同，后续做整车联调与参数固化。"),
    ("测速稳健性：", "HEP 切换点、PLL 失锁与低速启动工况验证。"),
    ("巡检功能：", "激光雷达 / 环境传感器 / 路径与任务管理。"),
], size=13.5, space_after=8)
add_image_placeholder(slide, 0.55, 4.12, 12.2, 1.32,
                      "建议内容：阶段成果照片 / 调试波形 / 整车与系统总览")
add_rect(slide, 0.55, 5.85, 12.2, 0.78, fill=LIGHT_TEAL, line=TEAL,
         line_width=0.9, radius=0.06)
add_text(slide, 0.78, 5.99, 11.7, 0.5,
         "本次答辩聚焦“站得稳、走得准、测得准”的运动控制基础；通信与巡检功能作为下一阶段扩展。",
         size=11.5, color=NAVY, bold=True, line_spacing=1.0)
add_notes(slide, "总结已完成内容和下一步；再次说明通信部分后续补充。")

# ---------------------------------------------------------------------------
# 21 谢谢
# ---------------------------------------------------------------------------
slide = new_slide(prs, NAVY)
add_rect(slide, 8.9, -1.2, 5.9, 5.9, fill=None, line=RGBColor(0x20, 0x4D, 0x6B),
         line_width=1.2, shape=MSO_SHAPE.OVAL)
add_rect(slide, 10.5, 2.3, 4.9, 4.9, fill=None, line=RGBColor(0x1A, 0x40, 0x5A),
         line_width=0.9, shape=MSO_SHAPE.OVAL)
add_rect(slide, 0.85, 2.3, 0.95, 0.055, fill=TEAL2, line=None,
         shape=MSO_SHAPE.RECTANGLE)
add_text(slide, 0.85, 2.6, 10.0, 0.9, "谢谢聆听", size=44, color=WHITE, bold=True,
         line_spacing=1.0)
add_text(slide, 0.88, 3.72, 9.0, 0.5, "敬请各位老师批评指正", size=20,
         color=RGBColor(0xB8, 0xD8, 0xEA), line_spacing=1.0)
add_text(slide, 0.88, 4.55, 9.0, 0.4, "Q & A", size=16, color=TEAL2, bold=True,
         line_spacing=1.0)
add_text(slide, 0.88, 6.45, 10.0, 0.3,
         "基于STM32F103C8T6的两轮自平衡巡检小车 · 运动控制部分",
         size=10.5, color=RGBColor(0x8F, 0xAD, 0xC4), line_spacing=1.0)
add_notes(slide, "感谢聆听，进入提问环节。")

prs.core_properties.title = "基于STM32F103C8T6的两轮自平衡巡检小车——课设答辩PPT草稿"
prs.core_properties.subject = "课设答辩PPT草稿（运动控制部分）"
prs.core_properties.author = "课设答辩"
prs.save(OUT)
print("saved:", OUT)
