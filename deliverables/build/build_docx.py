
# -*- coding: utf-8 -*-
"""Build the auto-aim dossier DOCX from Markdown-ish source files."""
import os, re, sys, glob
sys.path.insert(0, "/tmp/aim_doc/pylibs")
from docx import Document
from docx.shared import Pt, Cm, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_TAB_ALIGNMENT, WD_TAB_LEADER
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.section import WD_SECTION
from docx.oxml.ns import qn
from docx.oxml import OxmlElement

ROOT = "/home/minsu/RM/hnurmvision_edu"
DOCDIR = os.path.join(ROOT, "deliverables/build/doc")
ASSETS = os.path.join(ROOT, "deliverables/assets")
OUT = os.path.join(ROOT, "deliverables/RoboMaster自瞄系统全解析_答辩文档.docx")
BT = chr(96)

NAVY = RGBColor(0x0F, 0x2B, 0x4C)
BLUE = RGBColor(0x1F, 0x4E, 0x79)
MIDBLUE = RGBColor(0x2E, 0x75, 0xB6)
LIGHTGREY = RGBColor(0x80, 0x80, 0x80)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
BODY_FONT_EA = "宋体"
HEAD_FONT_EA = "微软雅黑"
BODY_FONT = "Times New Roman"
HEAD_FONT = "Arial"
CODE_FONT = "Consolas"

CALLOUTS = {
    "idea":   ("EAF3FB", "1F6FB2", "原理 · 为什么"),
    "exam":   ("FFF4E5", "E08A1E", "考点 · 答辩高频"),
    "defense":("EAF7EF", "2E8B57", "答辩话术 · 可直接说"),
    "warning":("FDECEC", "C0392B", "陷阱 · 不要踩"),
    "data":   ("F3F4F6", "6B7280", "数据 · 证据等级"),
    "note":   ("F7F9FC", "8FA6BF", "说明"),
}

def set_run_font(run, ea=BODY_FONT_EA, ascii_f=BODY_FONT, size=None, bold=None, color=None, italic=None):
    run.font.name = ascii_f
    rPr = run._element.get_or_add_rPr()
    rFonts = rPr.find(qn("w:rFonts"))
    if rFonts is None:
        rFonts = OxmlElement("w:rFonts"); rPr.append(rFonts)
    rFonts.set(qn("w:ascii"), ascii_f); rFonts.set(qn("w:hAnsi"), ascii_f); rFonts.set(qn("w:eastAsia"), ea)
    if size is not None: run.font.size = Pt(size)
    if bold is not None: run.font.bold = bold
    if italic is not None: run.font.italic = italic
    if color is not None: run.font.color.rgb = color

def style_font(style, ea, ascii_f, size, bold=False, color=None):
    style.font.name = ascii_f
    style.font.size = Pt(size)
    style.font.bold = bold
    if color is not None: style.font.color.rgb = color
    rPr = style.element.get_or_add_rPr()
    rFonts = rPr.find(qn("w:rFonts"))
    if rFonts is None:
        rFonts = OxmlElement("w:rFonts"); rPr.append(rFonts)
    rFonts.set(qn("w:ascii"), ascii_f); rFonts.set(qn("w:hAnsi"), ascii_f); rFonts.set(qn("w:eastAsia"), ea)

def set_cell_shading(cell, fill):
    tcPr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear"); shd.set(qn("w:color"), "auto"); shd.set(qn("w:fill"), fill)
    tcPr.append(shd)

def set_cell_margins(cell, top=80, bottom=80, left=120, right=120):
    tcPr = cell._tc.get_or_add_tcPr()
    mar = OxmlElement("w:tcMar")
    for tag, val in (("top", top), ("left", left), ("bottom", bottom), ("right", right)):
        e = OxmlElement("w:" + tag); e.set(qn("w:w"), str(val)); e.set(qn("w:type"), "dxa"); mar.append(e)
    tcPr.append(mar)

def set_cell_border(cell, **kwargs):
    tcPr = cell._tc.get_or_add_tcPr()
    tcBorders = tcPr.find(qn("w:tcBorders"))
    if tcBorders is None:
        tcBorders = OxmlElement("w:tcBorders"); tcPr.append(tcBorders)
    for edge in ("top", "left", "bottom", "right"):
        if edge in kwargs:
            data = kwargs[edge]
            el = tcBorders.find(qn("w:" + edge))
            if el is None:
                el = OxmlElement("w:" + edge); tcBorders.append(el)
            for k in ("val", "sz", "space", "color"):
                if k in data: el.set(qn("w:" + k), str(data[k]))

def para_border_bottom(p, color="1F4E79", sz=8, space=4):
    pPr = p._p.get_or_add_pPr()
    pBdr = OxmlElement("w:pBdr")
    bottom = OxmlElement("w:bottom")
    bottom.set(qn("w:val"), "single"); bottom.set(qn("w:sz"), str(sz)); bottom.set(qn("w:space"), str(space)); bottom.set(qn("w:color"), color)
    pBdr.append(bottom); pPr.append(pBdr)

def add_field(paragraph, instr, placeholder=""):
    run = paragraph.add_run()
    fld1 = OxmlElement("w:fldChar"); fld1.set(qn("w:fldCharType"), "begin")
    it = OxmlElement("w:instrText"); it.set(qn("xml:space"), "preserve"); it.text = instr
    fld2 = OxmlElement("w:fldChar"); fld2.set(qn("w:fldCharType"), "separate")
    t = OxmlElement("w:t"); t.text = placeholder
    fld3 = OxmlElement("w:fldChar"); fld3.set(qn("w:fldCharType"), "end")
    run._r.append(fld1); run._r.append(it); run._r.append(fld2); run._r.append(t); run._r.append(fld3)

INLINE = re.compile(r"(\$[^$\n]+\$|\*\*.+?\*\*|" + BT + r".+?" + BT + r"|\*[^*\n]+\*)")


MATH_CMDS = {
    "\\min": "min ", "\\max": "max ", "\\cdot": "·", "\\times": "×", "\\div": "÷",
    "\\le": "≤", "\\leq": "≤", "\\ge": "≥", "\\geq": "≥", "\\approx": "≈",
    "\\pm": "±", "\\sqrt": "√", "\\sum": "Σ", "\\Sigma": "Σ", "\\theta": "θ",
    "\\omega": "ω", "\\phi": "φ", "\\varphi": "φ", "\\Delta": "Δ", "\\delta": "δ",
    "\\sigma": "σ", "\\mu": "μ", "\\rho": "ρ", "\\pi": "π", "\\alpha": "α",
    "\\beta": "β", "\\gamma": "γ", "\\lambda": "λ", "\\infty": "∞", "\\partial": "∂",
    "\\left": "", "\\right": "", "\\,": " ", "\\;": " ", "\\!": "", "\\ ": " ",
}

def _prep_math(s):
    for k in sorted(MATH_CMDS, key=len, reverse=True):
        s = s.replace(k, MATH_CMDS[k])
    s = re.sub(r"\\text\{(.*?)\}", r"\1", s)
    s = re.sub(r"\\mathrm\{(.*?)\}", r"\1", s)
    s = re.sub(r"\\frac\{(.*?)\}\{(.*?)\}", r"(\1)/(\2)", s)
    return s

def add_math_runs(p, s, size=10.5, color=None, base_font="Cambria Math", ea="宋体"):
    s = _prep_math(s)
    if color is None:
        color = RGBColor(0x10, 0x30, 0x55)
    buf = []
    def flush():
        if buf:
            r = p.add_run("".join(buf)); set_run_font(r, ea, base_font, size, False, color)
            buf.clear()
    i = 0
    while i < len(s):
        ch = s[i]
        if ch in "_^" and i + 1 < len(s):
            flush()
            if s[i+1] == "{":
                j = s.find("}", i + 2)
                if j == -1:
                    buf.append(ch); i += 1; continue
                sub = s[i+2:j]; i = j + 1
            else:
                sub = s[i+1]; i += 2
            r = p.add_run(sub)
            set_run_font(r, ea, base_font, size, False, color)
            if ch == "_": r.font.subscript = True
            else: r.font.superscript = True
        else:
            buf.append(ch); i += 1
    flush()

def add_inline(p, text, ea=BODY_FONT_EA, ascii_f=BODY_FONT, size=10.5, color=None, bold_base=False):
    pos = 0
    for m in INLINE.finditer(text):
        if m.start() > pos:
            r = p.add_run(text[pos:m.start()]); set_run_font(r, ea, ascii_f, size, bold_base, color)
        tok = m.group(0)
        if tok.startswith("$") and tok.endswith("$") and len(tok) > 2:
            add_math_runs(p, tok[1:-1], size=size)
        elif tok.startswith("**") and tok.endswith("**"):
            r = p.add_run(tok[2:-2]); set_run_font(r, ea, ascii_f, size, True, color)
        elif tok.startswith(BT) and tok.endswith(BT):
            r = p.add_run(tok[1:-1]); set_run_font(r, "宋体", CODE_FONT, size - 0.5, False, RGBColor(0x9C, 0x27, 0x3A))
        else:
            r = p.add_run(tok[1:-1]); set_run_font(r, ea, ascii_f, size, bold_base, color, italic=True)
        pos = m.end()
    if pos < len(text):
        r = p.add_run(text[pos:]); set_run_font(r, ea, ascii_f, size, bold_base, color)

def setup_styles(doc):
    st = doc.styles
    normal = st["Normal"]
    style_font(normal, BODY_FONT_EA, BODY_FONT, 10.5, False, RGBColor(0x22, 0x22, 0x22))
    pf = normal.paragraph_format
    pf.line_spacing = 1.35; pf.space_before = Pt(0); pf.space_after = Pt(3)
    pf.first_line_indent = Cm(0.74); pf.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY

    h1 = st["Heading 1"]
    style_font(h1, HEAD_FONT_EA, HEAD_FONT, 20, True, NAVY)
    h1.paragraph_format.space_before = Pt(6); h1.paragraph_format.space_after = Pt(18)
    h1.paragraph_format.page_break_before = True; h1.paragraph_format.keep_with_next = True
    h1.paragraph_format.line_spacing = 1.15

    h2 = st["Heading 2"]
    style_font(h2, HEAD_FONT_EA, HEAD_FONT, 14.5, True, BLUE)
    h2.paragraph_format.space_before = Pt(14); h2.paragraph_format.space_after = Pt(6)
    h2.paragraph_format.keep_with_next = True; h2.paragraph_format.line_spacing = 1.15

    h3 = st["Heading 3"]
    style_font(h3, HEAD_FONT_EA, HEAD_FONT, 12, True, MIDBLUE)
    h3.paragraph_format.space_before = Pt(10); h3.paragraph_format.space_after = Pt(4)
    h3.paragraph_format.keep_with_next = True

    h4 = st["Heading 4"]
    style_font(h4, HEAD_FONT_EA, HEAD_FONT, 10.5, True, RGBColor(0x33, 0x33, 0x33))
    h4.paragraph_format.space_before = Pt(8); h4.paragraph_format.space_after = Pt(3)
    h4.paragraph_format.keep_with_next = True

    for name in ("List Bullet", "List Number"):
        try:
            s = st[name]; style_font(s, BODY_FONT_EA, BODY_FONT, 10.5)
            s.paragraph_format.line_spacing = 1.3; s.paragraph_format.space_after = Pt(2)
            s.paragraph_format.first_line_indent = Cm(0)
        except KeyError:
            pass

def setup_section(section, cover=False):
    section.page_width = Cm(21.0); section.page_height = Cm(29.7)
    if cover:
        for attr in ("top_margin", "bottom_margin", "left_margin", "right_margin", "header_distance", "footer_distance"):
            setattr(section, attr, Cm(0))
    else:
        section.top_margin = Cm(2.2); section.bottom_margin = Cm(2.0)
        section.left_margin = Cm(2.2); section.right_margin = Cm(2.2)
        section.header_distance = Cm(1.2); section.footer_distance = Cm(1.1)
        sectPr = section._sectPr
        for old in sectPr.findall(qn("w:pgNumType")):
            sectPr.remove(old)
        pnt = OxmlElement("w:pgNumType"); pnt.set(qn("w:start"), "1"); sectPr.append(pnt)

def add_header_footer(section):
    header = section.header
    header.is_linked_to_previous = False
    hp = header.paragraphs[0]; hp.text = ""
    hp.alignment = WD_ALIGN_PARAGRAPH.LEFT
    r = hp.add_run("从像素到命中 · RoboMaster 自瞄系统全解析")
    set_run_font(r, HEAD_FONT_EA, HEAD_FONT, 8.5, False, LIGHTGREY)
    hp.add_run("\t")
    r2 = hp.add_run("跃鹿战队算法组")
    set_run_font(r2, HEAD_FONT_EA, HEAD_FONT, 8.5, False, LIGHTGREY)
    hp.paragraph_format.tab_stops.add_tab_stop(Cm(16.6), WD_TAB_ALIGNMENT.RIGHT)
    para_border_bottom(hp, "C9D3E0", 4, 2)

    footer = section.footer
    footer.is_linked_to_previous = False
    fp = footer.paragraphs[0]; fp.text = ""
    fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = fp.add_run("第 "); set_run_font(r, HEAD_FONT_EA, HEAD_FONT, 8.5, False, LIGHTGREY)
    add_field(fp, "PAGE", "1")
    r = fp.add_run(" 页 / 共 "); set_run_font(r, HEAD_FONT_EA, HEAD_FONT, 8.5, False, LIGHTGREY)
    total = os.environ.get("DOC_TOTAL_PAGES", "")
    if total:
        r = fp.add_run(total); set_run_font(r, HEAD_FONT_EA, HEAD_FONT, 8.5, False, LIGHTGREY)
    else:
        add_field(fp, "NUMPAGES", "1")
    r = fp.add_run(" 页"); set_run_font(r, HEAD_FONT_EA, HEAD_FONT, 8.5, False, LIGHTGREY)

def add_cover(doc):
    sec = doc.sections[0]
    setup_section(sec, cover=True)
    p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(0); p.paragraph_format.space_after = Pt(0)
    p.paragraph_format.line_spacing = 1.0; p.paragraph_format.first_line_indent = Cm(0)
    p.add_run().add_picture(os.path.join(ASSETS, "cover.png"), width=Cm(20.95))
    new = doc.add_section(WD_SECTION.NEW_PAGE)
    setup_section(new, cover=False)
    add_header_footer(new)

def add_toc(doc):
    import json
    p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.LEFT
    p.paragraph_format.first_line_indent = Cm(0)
    r = p.add_run("目  录"); set_run_font(r, HEAD_FONT_EA, HEAD_FONT, 22, True, NAVY)
    p.paragraph_format.space_after = Pt(12)
    toc_path = os.environ.get("TOC_JSON", "")
    entries = None
    if toc_path and os.path.exists(toc_path):
        with open(toc_path, encoding="utf-8") as f:
            entries = json.load(f)
    if entries:
        for e in entries:
            lvl = int(e.get("level", 1)); txt = e.get("text", ""); page = e.get("page", "")
            tp = doc.add_paragraph(); tp.paragraph_format.first_line_indent = Cm(0)
            tp.paragraph_format.space_before = Pt(5 if lvl == 1 else 0)
            tp.paragraph_format.space_after = Pt(1 if lvl == 1 else 0)
            tp.paragraph_format.line_spacing = 1.0
            if lvl == 2:
                tp.paragraph_format.left_indent = Cm(0.8)
            try:
                tp.paragraph_format.tab_stops.add_tab_stop(Cm(16.6), WD_TAB_ALIGNMENT.RIGHT, WD_TAB_LEADER.DOTS)
            except Exception:
                pass
            r = tp.add_run(txt + "	" + str(page))
            if lvl == 1:
                set_run_font(r, HEAD_FONT_EA, HEAD_FONT, 11, True, NAVY)
            else:
                set_run_font(r, BODY_FONT_EA, BODY_FONT, 9.5, False, RGBColor(0x33, 0x33, 0x33))
        doc.add_page_break()
    else:
        p2 = doc.add_paragraph(); p2.paragraph_format.first_line_indent = Cm(0)
        add_field(p2, 'TOC \\o "1-2" \\h \\z \\u', "（目录生成中：请重新构建）")
        note = doc.add_paragraph(); note.paragraph_format.first_line_indent = Cm(0)
        note.paragraph_format.space_before = Pt(10)
        r = note.add_run("提示：本目录为自动生成。若显示占位文字，请重新运行构建脚本。")
        set_run_font(r, BODY_FONT_EA, BODY_FONT, 9, False, LIGHTGREY)
        doc.add_page_break(); doc.add_page_break()

def add_image(doc, path, caption="", width_cm=15.8):
    if not os.path.isabs(path):
        path = os.path.join(ROOT, path)
    if not os.path.exists(path):
        p = doc.add_paragraph(); r = p.add_run("[缺图：" + path + "]"); set_run_font(r, BODY_FONT_EA, BODY_FONT, 9, False, RGBColor(0xA6,0x1B,0x1B))
        return
    p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.first_line_indent = Cm(0); p.paragraph_format.space_before = Pt(6); p.paragraph_format.space_after = Pt(2)
    p.add_run().add_picture(path, width=Cm(width_cm))
    if caption:
        c = doc.add_paragraph(); c.alignment = WD_ALIGN_PARAGRAPH.CENTER
        c.paragraph_format.first_line_indent = Cm(0); c.paragraph_format.space_after = Pt(8)
        r = c.add_run(caption); set_run_font(r, BODY_FONT_EA, BODY_FONT, 9, False, LIGHTGREY)

def add_code(doc, lines):
    tbl = doc.add_table(rows=1, cols=1)
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    tbl.autofit = False
    cell = tbl.cell(0, 0); cell.width = Cm(16.6)
    set_cell_shading(cell, "F6F8FA")
    set_cell_margins(cell, 100, 100, 140, 140)
    set_cell_border(cell, left={"val": "single", "sz": 18, "color": "B8C4D4"}, top={"val": "single", "sz": 4, "color": "E1E7EF"},
                    bottom={"val": "single", "sz": 4, "color": "E1E7EF"}, right={"val": "single", "sz": 4, "color": "E1E7EF"})
    tblPr = tbl._tbl.tblPr
    tblW = OxmlElement("w:tblW"); tblW.set(qn("w:w"), "9400"); tblW.set(qn("w:type"), "dxa"); tblPr.append(tblW)
    p = cell.paragraphs[0]; p.alignment = WD_ALIGN_PARAGRAPH.LEFT
    p.paragraph_format.first_line_indent = Cm(0)
    p.paragraph_format.line_spacing = 1.0; p.paragraph_format.space_after = Pt(0)
    for i, line in enumerate(lines):
        r = p.add_run(line if line else " ")
        set_run_font(r, BODY_FONT_EA, CODE_FONT, 8.5, False, RGBColor(0x24, 0x29, 0x2E))
        if i != len(lines) - 1:
            r.add_break()
    spacer = doc.add_paragraph(); spacer.paragraph_format.space_after = Pt(2); spacer.paragraph_format.first_line_indent = Cm(0)

def add_formula(doc, text):
    p = doc.add_paragraph(); p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.first_line_indent = Cm(0)
    p.paragraph_format.space_before = Pt(4); p.paragraph_format.space_after = Pt(4)
    if text.startswith("$") and text.endswith("$"):
        text = text[1:-1]
    add_math_runs(p, text, size=11.5)


def add_callout(doc, kind, title, content_lines):
    fill, border, default_label = CALLOUTS.get(kind, CALLOUTS["note"])
    label = title if title else default_label
    tbl = doc.add_table(rows=1, cols=1)
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    tbl.autofit = False
    cell = tbl.cell(0, 0); cell.width = Cm(16.6)
    set_cell_shading(cell, fill)
    set_cell_margins(cell, 110, 110, 170, 160)
    set_cell_border(cell,
                    left={"val": "single", "sz": 30, "color": border},
                    top={"val": "single", "sz": 4, "color": fill},
                    bottom={"val": "single", "sz": 4, "color": fill},
                    right={"val": "single", "sz": 4, "color": fill})
    trPr = tbl.rows[0]._tr.get_or_add_trPr()
    cant = OxmlElement("w:cantSplit"); cant.set(qn("w:val"), "true"); trPr.append(cant)
    lp = cell.paragraphs[0]; lp.paragraph_format.first_line_indent = Cm(0)
    lp.paragraph_format.space_after = Pt(2)
    r = lp.add_run(label); set_run_font(r, HEAD_FONT_EA, HEAD_FONT, 9.5, True, RGBColor.from_string(border))
    for line in content_lines:
        line = line.rstrip()
        if not line:
            continue
        if line.startswith("- "):
            cp = cell.add_paragraph(); cp.paragraph_format.left_indent = Cm(0.35)
            cp.paragraph_format.first_line_indent = Cm(-0.35)
            cp.paragraph_format.space_after = Pt(1); cp.paragraph_format.line_spacing = 1.2
            add_inline(cp, "• " + line[2:], size=9.5)
        elif line.startswith("$$") and line.endswith("$$"):
            cp = cell.add_paragraph(); cp.alignment = WD_ALIGN_PARAGRAPH.CENTER
            cp.paragraph_format.first_line_indent = Cm(0); cp.paragraph_format.space_after = Pt(1)
            r = cp.add_run(line[2:-2]); set_run_font(r, "宋体", "Cambria Math", 10, False, RGBColor(0x10, 0x30, 0x55))
        else:
            cp = cell.add_paragraph(); cp.paragraph_format.first_line_indent = Cm(0)
            cp.paragraph_format.space_after = Pt(1); cp.paragraph_format.line_spacing = 1.2
            add_inline(cp, line, size=9.5)
    spacer = doc.add_paragraph(); spacer.paragraph_format.space_after = Pt(2); spacer.paragraph_format.first_line_indent = Cm(0)

def estimate_widths(rows):
    ncol = len(rows[0])
    weights = []
    for c in range(ncol):
        w = 0
        for row in rows:
            if c < len(row):
                txt = re.sub(r"\*\*|" + BT, "", row[c])
                l = sum(2 if ord(ch) > 255 else 1 for ch in txt)
                words = re.split(r"[\s/·，。；：、（）()]+", txt)
                longest = max([sum(2 if ord(ch) > 255 else 1 for ch in x) for x in words] + [0])
                w = max(w, l, int(longest * 1.25))
        weights.append(min(max(w, 4), 40))
    total = sum(weights)
    return [max(1.5, 16.6 * w / total) for w in weights]

def add_table(doc, rows, aligns):
    ncol = len(rows[0])
    tbl = doc.add_table(rows=0, cols=ncol)
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    tbl.autofit = False
    tbl.style = "Table Grid"
    widths = estimate_widths(rows)
    for ri, row in enumerate(rows):
        cells = tbl.add_row().cells
        for ci in range(ncol):
            cell = cells[ci]; cell.width = Cm(widths[ci])
            set_cell_margins(cell, 60, 60, 90, 90)
            txt = row[ci] if ci < len(row) else ""
            p = cell.paragraphs[0]
            p.paragraph_format.first_line_indent = Cm(0)
            p.paragraph_format.space_after = Pt(0); p.paragraph_format.line_spacing = 1.1
            if aligns[ci] == "center": p.alignment = WD_ALIGN_PARAGRAPH.CENTER
            elif aligns[ci] == "right": p.alignment = WD_ALIGN_PARAGRAPH.RIGHT
            if ri == 0:
                set_cell_shading(cell, "0F2B4C")
                add_inline(p, txt, ea=HEAD_FONT_EA, ascii_f=HEAD_FONT, size=8.8, color=WHITE, bold_base=True)
                for r in p.runs: r.font.bold = True
            else:
                if ri % 2 == 0: set_cell_shading(cell, "F3F6FA")
                add_inline(p, txt, size=8.8)
    tblPr = tbl._tbl.tblPr
    borders = OxmlElement("w:tblBorders")
    for edge in ("top", "left", "bottom", "right", "insideH", "insideV"):
        e = OxmlElement("w:" + edge)
        e.set(qn("w:val"), "single"); e.set(qn("w:sz"), "4"); e.set(qn("w:space"), "0"); e.set(qn("w:color"), "C9D3E0")
        borders.append(e)
    tblPr.append(borders)
    hdr_trPr = tbl.rows[0]._tr.get_or_add_trPr()
    hdr = OxmlElement("w:tblHeader"); hdr.set(qn("w:val"), "true"); hdr_trPr.append(hdr)
    for row in tbl.rows:
        trPr = row._tr.get_or_add_trPr()
        cant = OxmlElement("w:cantSplit"); cant.set(qn("w:val"), "true"); trPr.append(cant)
    spacer = doc.add_paragraph(); spacer.paragraph_format.space_after = Pt(2); spacer.paragraph_format.first_line_indent = Cm(0)

def parse_table(doc, lines, i):
    rows = []; aligns = None
    while i < len(lines) and lines[i].strip().startswith("|"):
        line = lines[i].strip()
        if re.match(r"^\|[\s:|-]+\|$", line) and not aligns:
            aligns = []
            for c in line.strip("|").split("|"):
                c = c.strip()
                aligns.append("center" if c.startswith(":") and c.endswith(":") else ("right" if c.endswith(":") else "left"))
            i += 1; continue
        cells = [c.strip() for c in line.strip("|").split("|")]
        rows.append(cells); i += 1
    if aligns is None:
        aligns = ["left"] * len(rows[0])
    if rows:
        add_table(doc, rows, aligns)
    return i

def render_md(doc, path):
    with open(path, encoding="utf-8") as f:
        lines = f.read().split("\n")
    i = 0
    while i < len(lines):
        s = lines[i].strip()
        if not s:
            i += 1; continue
        if s == "[[COVER]]":
            add_cover(doc); i += 1; continue
        if s == "[[TOC]]":
            add_toc(doc); i += 1; continue
        if s == "[[PAGEBREAK]]":
            doc.add_page_break(); i += 1; continue
        if s.startswith(BT * 3):
            j = i + 1; buf = []
            while j < len(lines) and not lines[j].strip().startswith(BT * 3):
                buf.append(lines[j].rstrip()); j += 1
            add_code(doc, buf); i = j + 1; continue
        if s.startswith(":::"):
            parts = s[3:].strip().split(" ", 1)
            kind = parts[0] if parts else "note"
            title = parts[1] if len(parts) > 1 else ""
            j = i + 1; buf = []
            while j < len(lines) and lines[j].strip() != ":::":
                buf.append(lines[j]); j += 1
            add_callout(doc, kind, title, buf); i = j + 1; continue
        if s.startswith("|"):
            i = parse_table(doc, lines, i); continue
        if s.startswith("!["):
            m = re.match(r"!\[(.*?)\]\((.*?)\)(?:\{w=([\d.]+)\})?", s)
            if m:
                add_image(doc, m.group(2), m.group(1), float(m.group(3)) if m.group(3) else 15.8)
            i += 1; continue
        if s.startswith("$$") and s.endswith("$$"):
            add_formula(doc, s[2:-2]); i += 1; continue
        if s.startswith("# "):
            p = doc.add_paragraph(style="Heading 1")
            add_inline(p, s[2:], ea=HEAD_FONT_EA, ascii_f=HEAD_FONT, size=20, color=NAVY, bold_base=True)
            for r in p.runs: r.font.bold = True
            i += 1; continue
        if s.startswith("## "):
            p = doc.add_paragraph(style="Heading 2")
            add_inline(p, s[3:], ea=HEAD_FONT_EA, ascii_f=HEAD_FONT, size=14.5, color=BLUE, bold_base=True)
            for r in p.runs: r.font.bold = True
            para_border_bottom(p, "C9D8E8", 6, 3)
            i += 1; continue
        if s.startswith("### "):
            p = doc.add_paragraph(style="Heading 3")
            add_inline(p, s[4:], ea=HEAD_FONT_EA, ascii_f=HEAD_FONT, size=12, color=MIDBLUE, bold_base=True)
            for r in p.runs: r.font.bold = True
            i += 1; continue
        if s.startswith("#### "):
            p = doc.add_paragraph(style="Heading 4")
            add_inline(p, s[5:], ea=HEAD_FONT_EA, ascii_f=HEAD_FONT, size=10.5, color=RGBColor(0x33,0x33,0x33), bold_base=True)
            for r in p.runs: r.font.bold = True
            i += 1; continue
        if s.startswith("- "):
            p = doc.add_paragraph(style="List Bullet")
            add_inline(p, s[2:]); i += 1; continue
        if re.match(r"^\d+\.\s", s):
            p = doc.add_paragraph()
            p.paragraph_format.first_line_indent = Cm(-0.55)
            p.paragraph_format.left_indent = Cm(0.55)
            p.paragraph_format.space_after = Pt(2)
            add_inline(p, s); i += 1; continue
        if s.startswith("> "):
            j = i; buf = []
            while j < len(lines) and lines[j].strip().startswith("> "):
                buf.append(lines[j].strip()[2:]); j += 1
            add_callout(doc, "note", "", buf); i = j; continue
        if s.startswith("%% "):
            p = doc.add_paragraph(); p.paragraph_format.first_line_indent = Cm(0)
            add_inline(p, s[3:]); i += 1; continue
        buf = [s]; j = i + 1
        while j < len(lines) and lines[j].strip() and not re.match(r"^(#|\||:::|%% |- |\d+\.\s|!\[|\$\$|> |" + BT * 3 + r"|\[\[)", lines[j].strip()):
            buf.append(lines[j].strip()); j += 1
        p = doc.add_paragraph()
        add_inline(p, "".join(buf)); i = j

def main():
    doc = Document()
    setup_styles(doc)
    setup_section(doc.sections[0], cover=True)
    settings = doc.settings.element
    uf = OxmlElement("w:updateFields"); uf.set(qn("w:val"), "true"); settings.append(uf)
    files = sorted(glob.glob(os.path.join(DOCDIR, "*.md")))
    if not files:
        print("NO SOURCE FILES"); return
    for f in files:
        print("rendering", os.path.basename(f))
        render_md(doc, f)
    cp = doc.core_properties
    cp.title = "从像素到命中：RoboMaster 自瞄系统全解析"
    cp.author = "跃鹿战队算法组"
    cp.subject = "RoboMaster 第二阶段自瞄系统设计、性能与答辩指南"
    cp.keywords = "RoboMaster, 自瞄, OpenCV, YOLO26-pose, PnP, 旋转目标, DPS"
    doc.save(OUT)
    print("SAVED", OUT, os.path.getsize(OUT))

if __name__ == "__main__":
    main()