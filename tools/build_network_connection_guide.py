from __future__ import annotations

import html
import re
from dataclasses import dataclass
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from docx import Document
from docx.enum.table import WD_ALIGN_VERTICAL, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Inches, Pt, RGBColor
from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_LEFT, TA_RIGHT
from reportlab.lib.pagesizes import letter
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import inch
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    Image as RLImage,
    PageBreak,
    Paragraph,
    SimpleDocTemplate,
    Spacer,
    Table,
    TableStyle,
)


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "docs" / "网页上位机换网与远程连接教程.md"
DOCX_OUTPUT = ROOT / "docs" / "网页上位机WiFi与热点局域网连接教程.docx"
PDF_OUTPUT = ROOT / "output" / "pdf" / "网页上位机WiFi与热点局域网连接教程.pdf"
DIAGRAM = ROOT / "docs_assets_min" / "network_access_flow.png"

FONT_BODY_NAME = "Microsoft YaHei"
FONT_CODE_NAME = "Consolas"
FONT_BODY_PATH = Path(r"C:\Windows\Fonts\msyh.ttc")
FONT_BOLD_PATH = Path(r"C:\Windows\Fonts\msyhbd.ttc")
FONT_CODE_PATH = Path(r"C:\Windows\Fonts\consola.ttf")

NAVY_HEX = "183B56"
BLUE_HEX = "1878A0"
TEAL_HEX = "16857A"
GOLD_HEX = "A16A00"
RED_HEX = "9B2C2C"
GRAY_HEX = "626C74"
LIGHT_BLUE_HEX = "E7F1F5"
LIGHT_TEAL_HEX = "E7F4F1"
LIGHT_GOLD_HEX = "FFF6DD"
LIGHT_RED_HEX = "FBEAEA"
CODE_FILL_HEX = "F3F6F7"


@dataclass
class Block:
    kind: str
    text: str
    level: int = 0
    meta: str = ""


def parse_markdown(path: Path) -> list[Block]:
    lines = path.read_text(encoding="utf-8").splitlines()
    blocks: list[Block] = []
    index = 0
    while index < len(lines):
        line = lines[index]
        stripped = line.strip()
        if not stripped:
            index += 1
            continue
        if stripped.startswith("```"):
            language = stripped[3:].strip()
            index += 1
            content: list[str] = []
            while index < len(lines) and not lines[index].strip().startswith("```"):
                content.append(lines[index])
                index += 1
            index += 1
            blocks.append(Block("code", "\n".join(content), meta=language))
            continue
        callout = re.fullmatch(r"> \[!(IMPORTANT|WARNING|NOTE)\]", stripped)
        if callout:
            index += 1
            content: list[str] = []
            while index < len(lines) and lines[index].lstrip().startswith(">"):
                content.append(lines[index].lstrip()[1:].strip())
                index += 1
            blocks.append(Block("callout", " ".join(content), meta=callout.group(1)))
            continue
        heading = re.match(r"^(#{1,3})\s+(.+)$", stripped)
        if heading:
            blocks.append(Block("heading", heading.group(2), level=len(heading.group(1))))
            index += 1
            continue
        if stripped.startswith("- "):
            blocks.append(Block("bullet", stripped[2:].strip()))
            index += 1
            continue
        numbered = re.match(r"^\d+\.\s+(.+)$", stripped)
        if numbered:
            blocks.append(Block("number", numbered.group(1)))
            index += 1
            continue
        paragraph = [stripped]
        index += 1
        while index < len(lines):
            candidate = lines[index].strip()
            if not candidate or candidate.startswith(("#", "- ", "```", ">")) or re.match(r"^\d+\.\s+", candidate):
                break
            paragraph.append(candidate)
            index += 1
        blocks.append(Block("paragraph", " ".join(paragraph)))
    return blocks


def create_diagram() -> None:
    DIAGRAM.parent.mkdir(parents=True, exist_ok=True)
    width, height = 1500, 520
    image = Image.new("RGB", (width, height), "#F7FAFB")
    draw = ImageDraw.Draw(image)
    regular = ImageFont.truetype(str(FONT_BODY_PATH), 34, index=0)
    small = ImageFont.truetype(str(FONT_BODY_PATH), 25, index=0)
    bold = ImageFont.truetype(str(FONT_BOLD_PATH), 34, index=0)

    def box(bounds, title, lines, fill, outline):
        draw.rounded_rectangle(bounds, radius=18, fill=fill, outline=outline, width=3)
        x0, y0, _, _ = bounds
        draw.text((x0 + 28, y0 + 24), title, font=bold, fill="#183B56")
        for offset, line in enumerate(lines):
            draw.text((x0 + 28, y0 + 88 + offset * 40), line, font=small, fill="#3F4D54")

    box((40, 105, 390, 410), "RK3588 板端", ["WiFi: wlan0", "Dashboard: 8088", "Camera: 8080"], "#E7F4F1", "#16857A")
    box((575, 105, 925, 410), "路由器 / 手机热点", ["分配局域网 IP", "必须允许设备互访", "换网后 IP 会变化"], "#FFF6DD", "#A16A00")
    box((1110, 105, 1460, 410), "电脑 / 评委端", ["连接同一个网络", "浏览器访问 8088", "相机诊断: 8080"], "#EEF1F3", "#626C74")

    def arrow(start, end, color, label, label_xy):
        draw.line((start, end), fill=color, width=7)
        ex, ey = end
        sx, sy = start
        angle_x = 18 if ex > sx else -18
        draw.polygon([(ex, ey), (ex - angle_x, ey - 12), (ex - angle_x, ey + 12)], fill=color)
        draw.text(label_xy, label, font=regular, fill=color)

    arrow((390, 255), (575, 255), "#1878A0", "连接 WiFi", (410, 185))
    arrow((925, 255), (1110, 255), "#1878A0", "局域网直连", (940, 185))
    image.save(DIAGRAM)


def set_docx_run_font(run, *, name=FONT_BODY_NAME, size=11, color=None, bold=None):
    run.font.name = name
    fonts = run._element.get_or_add_rPr().rFonts
    for key in ("w:eastAsia", "w:ascii", "w:hAnsi"):
        fonts.set(qn(key), name)
    run.font.size = Pt(size)
    if color:
        run.font.color.rgb = RGBColor.from_string(color)
    if bold is not None:
        run.bold = bold


def set_cell_shading(cell, fill: str):
    tc_pr = cell._tc.get_or_add_tcPr()
    shading = tc_pr.find(qn("w:shd"))
    if shading is None:
        shading = OxmlElement("w:shd")
        tc_pr.append(shading)
    shading.set(qn("w:fill"), fill)


def set_cell_margins(cell, top=80, start=120, bottom=80, end=120):
    tc_pr = cell._tc.get_or_add_tcPr()
    margins = tc_pr.first_child_found_in("w:tcMar")
    if margins is None:
        margins = OxmlElement("w:tcMar")
        tc_pr.append(margins)
    for name, value in (("top", top), ("start", start), ("bottom", bottom), ("end", end)):
        node = margins.find(qn(f"w:{name}"))
        if node is None:
            node = OxmlElement(f"w:{name}")
            margins.append(node)
        node.set(qn("w:w"), str(value))
        node.set(qn("w:type"), "dxa")


def set_table_geometry(table, widths: list[int], indent=120):
    total = sum(widths)
    table.autofit = False
    table.alignment = WD_TABLE_ALIGNMENT.LEFT
    props = table._tbl.tblPr
    table_width = props.find(qn("w:tblW"))
    if table_width is None:
        table_width = OxmlElement("w:tblW")
    if table_width.getparent() is None:
        props.append(table_width)
    table_width.set(qn("w:w"), str(total))
    table_width.set(qn("w:type"), "dxa")
    table_indent = props.find(qn("w:tblInd")) or OxmlElement("w:tblInd")
    if table_indent.getparent() is None:
        props.append(table_indent)
    table_indent.set(qn("w:w"), str(indent))
    table_indent.set(qn("w:type"), "dxa")
    grid = table._tbl.tblGrid
    for child in list(grid):
        grid.remove(child)
    for width in widths:
        column = OxmlElement("w:gridCol")
        column.set(qn("w:w"), str(width))
        grid.append(column)
    for row in table.rows:
        for index, cell in enumerate(row.cells):
            width = widths[index]
            tc_width = cell._tc.get_or_add_tcPr().find(qn("w:tcW"))
            if tc_width is None:
                tc_width = OxmlElement("w:tcW")
            if tc_width.getparent() is None:
                cell._tc.get_or_add_tcPr().append(tc_width)
            tc_width.set(qn("w:w"), str(width))
            tc_width.set(qn("w:type"), "dxa")
            set_cell_margins(cell)
            cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER


def add_docx_inline(paragraph, text: str, *, size=11, color=None, bold=False):
    for part in re.split(r"(`[^`]+`|\*\*[^*]+\*\*)", text):
        if not part:
            continue
        if part.startswith("`") and part.endswith("`"):
            set_docx_run_font(paragraph.add_run(part[1:-1]), name=FONT_CODE_NAME, size=9.3, color=NAVY_HEX)
        elif part.startswith("**") and part.endswith("**"):
            set_docx_run_font(paragraph.add_run(part[2:-2]), size=size, color=color, bold=True)
        else:
            set_docx_run_font(paragraph.add_run(part), size=size, color=color, bold=bold)


def add_docx_page_number(paragraph):
    paragraph.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    set_docx_run_font(paragraph.add_run("第 "), size=9, color=GRAY_HEX)
    run = paragraph.add_run()
    begin = OxmlElement("w:fldChar")
    begin.set(qn("w:fldCharType"), "begin")
    instruction = OxmlElement("w:instrText")
    instruction.set(qn("xml:space"), "preserve")
    instruction.text = " PAGE "
    end = OxmlElement("w:fldChar")
    end.set(qn("w:fldCharType"), "end")
    run._r.extend([begin, instruction, end])
    set_docx_run_font(run, size=9, color=GRAY_HEX)
    set_docx_run_font(paragraph.add_run(" 页"), size=9, color=GRAY_HEX)


def configure_docx_styles(document: Document):
    normal = document.styles["Normal"]
    normal.font.name = FONT_BODY_NAME
    normal._element.rPr.rFonts.set(qn("w:eastAsia"), FONT_BODY_NAME)
    normal.font.size = Pt(11)
    normal.paragraph_format.space_after = Pt(6)
    normal.paragraph_format.line_spacing = 1.25
    for name, size, color, before, after in (
        ("Heading 1", 16, BLUE_HEX, 18, 10),
        ("Heading 2", 13, BLUE_HEX, 14, 7),
        ("Heading 3", 12, NAVY_HEX, 10, 5),
    ):
        style = document.styles[name]
        style.font.name = FONT_BODY_NAME
        style._element.rPr.rFonts.set(qn("w:eastAsia"), FONT_BODY_NAME)
        style.font.size = Pt(size)
        style.font.bold = True
        style.font.color.rgb = RGBColor.from_string(color)
        style.paragraph_format.space_before = Pt(before)
        style.paragraph_format.space_after = Pt(after)
        style.paragraph_format.keep_with_next = True
    for name in ("List Bullet", "List Number"):
        style = document.styles[name]
        style.font.name = FONT_BODY_NAME
        style._element.rPr.rFonts.set(qn("w:eastAsia"), FONT_BODY_NAME)
        style.font.size = Pt(11)
        style.paragraph_format.left_indent = Inches(0.375)
        style.paragraph_format.first_line_indent = Inches(-0.188)
        style.paragraph_format.space_after = Pt(4)
        style.paragraph_format.line_spacing = 1.25


def add_docx_quick_table(document: Document):
    rows = [
        ("获取板端 IP", "ip -4 addr show wlan0"),
        ("网页上位机", "http://<BOARD_LAN_IP>:8088"),
        ("相机状态", "http://<BOARD_LAN_IP>:8080/status.json"),
        ("局域网 SSH", "ssh cat@<BOARD_LAN_IP>"),
    ]
    table = document.add_table(rows=0, cols=2)
    table.style = "Table Grid"
    for label, value in rows:
        cells = table.add_row().cells
        set_cell_shading(cells[0], LIGHT_BLUE_HEX)
        p0, p1 = cells[0].paragraphs[0], cells[1].paragraphs[0]
        p0.paragraph_format.space_after = p1.paragraph_format.space_after = Pt(0)
        set_docx_run_font(p0.add_run(label), size=10.5, color=NAVY_HEX, bold=True)
        set_docx_run_font(p1.add_run(value), name=FONT_CODE_NAME, size=9.2, color=NAVY_HEX)
    set_table_geometry(table, [2700, 6660])


def add_docx_callout(document: Document, block: Block):
    palette = {
        "IMPORTANT": (LIGHT_TEAL_HEX, TEAL_HEX, "重要"),
        "WARNING": (LIGHT_RED_HEX, RED_HEX, "警告"),
        "NOTE": (LIGHT_GOLD_HEX, GOLD_HEX, "提示"),
    }
    fill, color, label = palette[block.meta]
    table = document.add_table(rows=1, cols=1)
    table.style = "Table Grid"
    cell = table.cell(0, 0)
    set_cell_shading(cell, fill)
    paragraph = cell.paragraphs[0]
    paragraph.paragraph_format.space_after = Pt(0)
    set_docx_run_font(paragraph.add_run(label + "  "), size=10.5, color=color, bold=True)
    add_docx_inline(paragraph, block.text, size=10.5, color=NAVY_HEX)
    set_table_geometry(table, [9360])


def add_docx_code(document: Document, block: Block):
    table = document.add_table(rows=1, cols=1)
    cell = table.cell(0, 0)
    set_cell_shading(cell, CODE_FILL_HEX)
    paragraph = cell.paragraphs[0]
    paragraph.paragraph_format.space_after = Pt(0)
    paragraph.paragraph_format.line_spacing = 1.05
    for index, line in enumerate(block.text.splitlines() or [""]):
        if index:
            paragraph.add_run().add_break()
        set_docx_run_font(paragraph.add_run(line), name=FONT_CODE_NAME, size=8.6, color=NAVY_HEX)
    set_table_geometry(table, [9360])


def build_docx(blocks: list[Block]) -> None:
    document = Document()
    configure_docx_styles(document)
    section = document.sections[0]
    section.page_width = Inches(8.5)
    section.page_height = Inches(11)
    for edge in ("top_margin", "bottom_margin", "left_margin", "right_margin"):
        setattr(section, edge, Inches(1))
    section.header_distance = Inches(0.492)
    section.footer_distance = Inches(0.492)
    section.different_first_page_header_footer = True
    header = section.header.paragraphs[0]
    set_docx_run_font(header.add_run("RK3588 网页上位机 | WiFi 与热点局域网连接"), size=9, color=GRAY_HEX)
    add_docx_page_number(section.footer.paragraphs[0])

    for _ in range(4):
        document.add_paragraph()
    kicker = document.add_paragraph()
    kicker.alignment = WD_ALIGN_PARAGRAPH.CENTER
    kicker.paragraph_format.space_after = Pt(16)
    set_docx_run_font(kicker.add_run("RK3588 / RT-Thread / Local Network"), size=12, color=TEAL_HEX, bold=True)
    title = document.add_paragraph()
    title.alignment = WD_ALIGN_PARAGRAPH.CENTER
    title.paragraph_format.space_after = Pt(12)
    set_docx_run_font(title.add_run("网页上位机 WiFi 与热点局域网连接教程"), size=25, color=NAVY_HEX, bold=True)
    subtitle = document.add_paragraph()
    subtitle.alignment = WD_ALIGN_PARAGRAPH.CENTER
    subtitle.paragraph_format.space_after = Pt(26)
    set_docx_run_font(subtitle.add_run("路由器 WiFi / 比赛 WiFi / 手机热点"), size=14, color=BLUE_HEX)
    lead = document.add_paragraph()
    lead.alignment = WD_ALIGN_PARAGRAPH.CENTER
    lead.paragraph_format.space_after = Pt(26)
    set_docx_run_font(lead.add_run("网页入口：http://<BOARD_LAN_IP>:8088"), name=FONT_CODE_NAME, size=10.5, color=NAVY_HEX, bold=True)
    document.add_picture(str(DIAGRAM), width=Inches(6.5))
    caption = document.add_paragraph("现场实测版 | 2026-07-18")
    caption.alignment = WD_ALIGN_PARAGRAPH.CENTER
    set_docx_run_font(caption.runs[0], size=9.5, color=GRAY_HEX)
    document.add_page_break()

    document.add_paragraph("快速入口", style="Heading 1")
    add_docx_quick_table(document)
    add_docx_callout(document, Block("callout", "电脑与板子必须连接同一个 WiFi 或热点；换网后重新获取 wlan0 的局域网 IP。", meta="IMPORTANT"))
    document.add_paragraph("章节索引", style="Heading 1")
    for block in blocks:
        if block.kind == "heading" and block.level == 2:
            paragraph = document.add_paragraph(style="List Bullet")
            add_docx_inline(paragraph, block.text, size=10.5, color=NAVY_HEX)
    document.add_page_break()

    skipped_title = False
    for block in blocks:
        if block.kind == "heading" and block.level == 1 and not skipped_title:
            skipped_title = True
            continue
        if block.kind == "heading":
            document.add_paragraph(block.text, style=f"Heading {min(block.level - 1, 3)}")
        elif block.kind == "paragraph":
            paragraph = document.add_paragraph()
            add_docx_inline(paragraph, block.text)
        elif block.kind == "bullet":
            paragraph = document.add_paragraph(style="List Bullet")
            add_docx_inline(paragraph, block.text)
        elif block.kind == "number":
            paragraph = document.add_paragraph(style="List Number")
            add_docx_inline(paragraph, block.text)
        elif block.kind == "callout":
            add_docx_callout(document, block)
        elif block.kind == "code":
            add_docx_code(document, block)
    DOCX_OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    document.save(DOCX_OUTPUT)


def register_pdf_fonts():
    pdfmetrics.registerFont(TTFont("YaHei", str(FONT_BODY_PATH), subfontIndex=0))
    pdfmetrics.registerFont(TTFont("YaHeiBold", str(FONT_BOLD_PATH), subfontIndex=0))
    pdfmetrics.registerFont(TTFont("Consolas", str(FONT_CODE_PATH)))


def pdf_inline(text: str) -> str:
    escaped = html.escape(text)
    escaped = re.sub(r"`([^`]+)`", r'<font name="Consolas" color="#183B56">\1</font>', escaped)
    escaped = re.sub(r"\*\*([^*]+)\*\*", r'<font name="YaHeiBold">\1</font>', escaped)
    return escaped


def pdf_styles():
    base = getSampleStyleSheet()
    return {
        "body": ParagraphStyle("body", parent=base["BodyText"], fontName="YaHei", fontSize=10.5, leading=15.2, spaceAfter=6, wordWrap="CJK", allowWidows=0, allowOrphans=0),
        "h1": ParagraphStyle("h1", fontName="YaHeiBold", fontSize=16, leading=21, textColor=colors.HexColor("#1878A0"), spaceBefore=18, spaceAfter=10, keepWithNext=True, wordWrap="CJK"),
        "h2": ParagraphStyle("h2", fontName="YaHeiBold", fontSize=13, leading=18, textColor=colors.HexColor("#1878A0"), spaceBefore=14, spaceAfter=7, keepWithNext=True, wordWrap="CJK"),
        "h3": ParagraphStyle("h3", fontName="YaHeiBold", fontSize=12, leading=17, textColor=colors.HexColor("#183B56"), spaceBefore=10, spaceAfter=5, keepWithNext=True, wordWrap="CJK"),
        "bullet": ParagraphStyle("bullet", fontName="YaHei", fontSize=10.5, leading=15.2, leftIndent=27, firstLineIndent=-14, bulletIndent=7, spaceAfter=4, wordWrap="CJK"),
        "number": ParagraphStyle("number", fontName="YaHei", fontSize=10.5, leading=15.2, leftIndent=27, firstLineIndent=-17, spaceAfter=4, wordWrap="CJK"),
        "code": ParagraphStyle("code", fontName="Consolas", fontSize=8.2, leading=11.5, textColor=colors.HexColor("#183B56"), wordWrap="CJK"),
        "callout": ParagraphStyle("callout", fontName="YaHei", fontSize=10, leading=14.5, textColor=colors.HexColor("#183B56"), wordWrap="CJK"),
        "toc": ParagraphStyle("toc", fontName="YaHei", fontSize=9.6, leading=14, textColor=colors.HexColor("#183B56"), wordWrap="CJK"),
    }


def pdf_quick_table(styles):
    rows = [
        ("获取板端 IP", "ip -4 addr show wlan0"),
        ("网页上位机", "http://<BOARD_LAN_IP>:8088"),
        ("相机状态", "http://<BOARD_LAN_IP>:8080/status.json"),
        ("局域网 SSH", "ssh cat@<BOARD_LAN_IP>"),
    ]
    data = [[Paragraph(label, ParagraphStyle("ql", fontName="YaHeiBold", fontSize=9.5, leading=13, textColor=colors.HexColor("#183B56"), wordWrap="CJK")), Paragraph(html.escape(value), ParagraphStyle("qv", fontName="Consolas", fontSize=8.5, leading=12, textColor=colors.HexColor("#183B56"), wordWrap="CJK"))] for label, value in rows]
    table = Table(data, colWidths=[1.55 * inch, 4.95 * inch], hAlign="LEFT")
    table.setStyle(TableStyle([("BACKGROUND", (0, 0), (0, -1), colors.HexColor("#E7F1F5")), ("GRID", (0, 0), (-1, -1), 0.45, colors.HexColor("#A8BBC4")), ("VALIGN", (0, 0), (-1, -1), "MIDDLE"), ("LEFTPADDING", (0, 0), (-1, -1), 8), ("RIGHTPADDING", (0, 0), (-1, -1), 8), ("TOPPADDING", (0, 0), (-1, -1), 7), ("BOTTOMPADDING", (0, 0), (-1, -1), 7)]))
    return table


def pdf_callout(block: Block, styles):
    palette = {
        "IMPORTANT": ("#E7F4F1", "#16857A", "重要"),
        "WARNING": ("#FBEAEA", "#9B2C2C", "警告"),
        "NOTE": ("#FFF6DD", "#A16A00", "提示"),
    }
    fill, accent, label = palette[block.meta]
    content = Paragraph(f'<font name="YaHeiBold" color="{accent}">{label}  </font>{pdf_inline(block.text)}', styles["callout"])
    table = Table([[content]], colWidths=[6.5 * inch], hAlign="LEFT")
    table.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.HexColor(fill)), ("BOX", (0, 0), (-1, -1), 0.7, colors.HexColor(accent)), ("LEFTPADDING", (0, 0), (-1, -1), 10), ("RIGHTPADDING", (0, 0), (-1, -1), 10), ("TOPPADDING", (0, 0), (-1, -1), 8), ("BOTTOMPADDING", (0, 0), (-1, -1), 8)]))
    return table


def pdf_code(block: Block, styles):
    content = "<br/>".join(html.escape(line) if line else " " for line in block.text.splitlines())
    table = Table([[Paragraph(content, styles["code"])]], colWidths=[6.5 * inch], hAlign="LEFT")
    table.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.HexColor("#F3F6F7")), ("BOX", (0, 0), (-1, -1), 0.45, colors.HexColor("#B8C6CC")), ("LEFTPADDING", (0, 0), (-1, -1), 9), ("RIGHTPADDING", (0, 0), (-1, -1), 9), ("TOPPADDING", (0, 0), (-1, -1), 7), ("BOTTOMPADDING", (0, 0), (-1, -1), 7)]))
    return table


def draw_pdf_header_footer(canvas, document):
    canvas.saveState()
    if document.page > 1:
        canvas.setFont("YaHei", 8.5)
        canvas.setFillColor(colors.HexColor("#626C74"))
        canvas.drawString(inch, letter[1] - 0.55 * inch, "RK3588 网页上位机 | WiFi 与热点局域网连接")
        canvas.setStrokeColor(colors.HexColor("#D7E0E4"))
        canvas.line(inch, letter[1] - 0.62 * inch, letter[0] - inch, letter[1] - 0.62 * inch)
        canvas.drawRightString(letter[0] - inch, 0.55 * inch, f"第 {document.page} 页")
    canvas.restoreState()


def build_pdf(blocks: list[Block]) -> None:
    register_pdf_fonts()
    styles = pdf_styles()
    story = [
        Spacer(1, 1.05 * inch),
        Paragraph("RK3588 / RT-Thread / Local Network", ParagraphStyle("kicker", fontName="YaHeiBold", fontSize=12, textColor=colors.HexColor("#16857A"), alignment=TA_CENTER, spaceAfter=16)),
        Paragraph("网页上位机 WiFi 与热点局域网连接教程", ParagraphStyle("title", fontName="YaHeiBold", fontSize=25, leading=32, textColor=colors.HexColor("#183B56"), alignment=TA_CENTER, spaceAfter=12, wordWrap="CJK")),
        Paragraph("路由器 WiFi / 比赛 WiFi / 手机热点", ParagraphStyle("subtitle", fontName="YaHei", fontSize=14, leading=20, textColor=colors.HexColor("#1878A0"), alignment=TA_CENTER, spaceAfter=20, wordWrap="CJK")),
        Paragraph("网页入口：http://&lt;BOARD_LAN_IP&gt;:8088", ParagraphStyle("lead", fontName="Consolas", fontSize=9.5, textColor=colors.HexColor("#183B56"), alignment=TA_CENTER, spaceAfter=18)),
        RLImage(str(DIAGRAM), width=6.5 * inch, height=2.25 * inch),
        Spacer(1, 0.5 * inch),
        Paragraph("现场实测版 | 2026-07-18", ParagraphStyle("edition", fontName="YaHei", fontSize=9.5, textColor=colors.HexColor("#626C74"), alignment=TA_CENTER)),
        PageBreak(),
        Paragraph("快速入口", styles["h1"]),
        pdf_quick_table(styles),
        Spacer(1, 10),
        pdf_callout(Block("callout", "电脑与板子必须连接同一个 WiFi 或热点；换网后重新获取 wlan0 的局域网 IP。", meta="IMPORTANT"), styles),
        Paragraph("章节索引", styles["h1"]),
    ]
    headings = [block.text for block in blocks if block.kind == "heading" and block.level == 2]
    left, right = headings[:7], headings[7:]
    toc_rows = []
    for index in range(max(len(left), len(right))):
        row = []
        for group in (left, right):
            value = group[index] if index < len(group) else ""
            row.append(Paragraph(pdf_inline(value), styles["toc"]))
        toc_rows.append(row)
    toc = Table(toc_rows, colWidths=[3.15 * inch, 3.15 * inch], hAlign="LEFT")
    toc.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "TOP"), ("LEFTPADDING", (0, 0), (-1, -1), 5), ("RIGHTPADDING", (0, 0), (-1, -1), 5), ("TOPPADDING", (0, 0), (-1, -1), 3), ("BOTTOMPADDING", (0, 0), (-1, -1), 3)]))
    story.extend([toc, PageBreak()])

    number = 0
    skipped_title = False
    for block in blocks:
        if block.kind == "heading" and block.level == 1 and not skipped_title:
            skipped_title = True
            continue
        if block.kind == "heading":
            story.append(Paragraph(pdf_inline(block.text), styles[f"h{min(block.level - 1, 3)}"]))
        elif block.kind == "paragraph":
            story.append(Paragraph(pdf_inline(block.text), styles["body"]))
        elif block.kind == "bullet":
            story.append(Paragraph(pdf_inline(block.text), styles["bullet"], bulletText="•"))
        elif block.kind == "number":
            number += 1
            story.append(Paragraph(f"{number}. {pdf_inline(block.text)}", styles["number"]))
        elif block.kind == "callout":
            story.extend([pdf_callout(block, styles), Spacer(1, 5)])
        elif block.kind == "code":
            story.extend([pdf_code(block, styles), Spacer(1, 5)])
        if block.kind != "number":
            number = 0

    PDF_OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    document = SimpleDocTemplate(str(PDF_OUTPUT), pagesize=letter, rightMargin=inch, leftMargin=inch, topMargin=0.78 * inch, bottomMargin=0.78 * inch, title="RK3588 网页上位机 WiFi 与热点局域网连接教程", author="家具关键尺寸检测与三维数据采集系统")
    document.build(story, onFirstPage=draw_pdf_header_footer, onLaterPages=draw_pdf_header_footer)


def main() -> None:
    blocks = parse_markdown(SOURCE)
    create_diagram()
    build_docx(blocks)
    build_pdf(blocks)
    print(DOCX_OUTPUT)
    print(PDF_OUTPUT)


if __name__ == "__main__":
    main()
