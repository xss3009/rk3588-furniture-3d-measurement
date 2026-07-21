from __future__ import annotations

import html
import re
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_LEFT, TA_RIGHT
from reportlab.lib.pagesizes import letter
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import inch
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    CondPageBreak,
    PageBreak,
    Paragraph,
    SimpleDocTemplate,
    Spacer,
    Table,
    TableStyle,
)


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "docs" / "现场实测答辩问答.md"
OUTPUT = ROOT / "output" / "pdf" / "现场实测答辩问答.pdf"

FONT_BODY = "MicrosoftYaHei"
FONT_BOLD = "MicrosoftYaHeiBold"
FONT_PATH = Path(r"C:\Windows\Fonts\msyh.ttc")
FONT_BOLD_PATH = Path(r"C:\Windows\Fonts\msyhbd.ttc")

NAVY = colors.HexColor("#1F3A5F")
BLUE = colors.HexColor("#2E74B5")
DARK_BLUE = colors.HexColor("#1F4D78")
GOLD = colors.HexColor("#9A7212")
GRAY = colors.HexColor("#666B73")
LIGHT_FILL = colors.HexColor("#E8EEF5")
CALLOUT_FILL = colors.HexColor("#F4F6F9")


def register_fonts():
    pdfmetrics.registerFont(TTFont(FONT_BODY, str(FONT_PATH), subfontIndex=0))
    pdfmetrics.registerFont(TTFont(FONT_BOLD, str(FONT_BOLD_PATH), subfontIndex=0))


def inline_markup(text: str) -> str:
    escaped = html.escape(text)
    escaped = re.sub(r"`([^`]+)`", rf'<font color="#1F4D78">\1</font>', escaped)
    escaped = re.sub(r"\*\*([^*]+)\*\*", rf'<font name="{FONT_BOLD}">\1</font>', escaped)
    return escaped


def build_styles():
    base = getSampleStyleSheet()
    styles = {
        "body": ParagraphStyle(
            "BodyChinese",
            parent=base["BodyText"],
            fontName=FONT_BODY,
            fontSize=10.5,
            leading=15.2,
            textColor=colors.black,
            spaceAfter=6,
            wordWrap="CJK",
            allowWidows=0,
            allowOrphans=0,
        ),
        "h1": ParagraphStyle(
            "Heading1Chinese",
            parent=base["Heading1"],
            fontName=FONT_BOLD,
            fontSize=16,
            leading=21,
            textColor=BLUE,
            spaceBefore=18,
            spaceAfter=10,
            keepWithNext=True,
            wordWrap="CJK",
        ),
        "h2": ParagraphStyle(
            "Heading2Chinese",
            parent=base["Heading2"],
            fontName=FONT_BOLD,
            fontSize=12.5,
            leading=17,
            textColor=DARK_BLUE,
            spaceBefore=12,
            spaceAfter=6,
            keepWithNext=True,
            wordWrap="CJK",
        ),
        "bullet": ParagraphStyle(
            "BulletChinese",
            parent=base["BodyText"],
            fontName=FONT_BODY,
            fontSize=10.5,
            leading=15.2,
            leftIndent=27,
            firstLineIndent=-14,
            bulletIndent=7,
            spaceAfter=4,
            wordWrap="CJK",
        ),
        "toc": ParagraphStyle(
            "TocChinese",
            parent=base["BodyText"],
            fontName=FONT_BODY,
            fontSize=11,
            leading=16,
            leftIndent=20,
            firstLineIndent=-10,
            spaceAfter=5,
            textColor=NAVY,
            wordWrap="CJK",
        ),
        "table_label": ParagraphStyle(
            "TableLabel",
            fontName=FONT_BOLD,
            fontSize=9.5,
            leading=13,
            textColor=NAVY,
            wordWrap="CJK",
        ),
        "table_value": ParagraphStyle(
            "TableValue",
            fontName=FONT_BODY,
            fontSize=9.5,
            leading=13,
            wordWrap="CJK",
        ),
        "callout": ParagraphStyle(
            "CalloutChinese",
            fontName=FONT_BODY,
            fontSize=10,
            leading=14.5,
            textColor=NAVY,
            wordWrap="CJK",
        ),
    }
    return styles


def draw_header_footer(canvas, doc):
    canvas.saveState()
    if doc.page > 1:
        canvas.setFont(FONT_BODY, 8.5)
        canvas.setFillColor(GRAY)
        canvas.drawString(inch, letter[1] - 0.55 * inch, "家具关键尺寸检测与三维数据采集系统  |  现场答辩参考")
        canvas.setStrokeColor(colors.HexColor("#D7DBE2"))
        canvas.setLineWidth(0.5)
        canvas.line(inch, letter[1] - 0.62 * inch, letter[0] - inch, letter[1] - 0.62 * inch)
        canvas.drawRightString(letter[0] - inch, 0.55 * inch, f"第 {doc.page} 页")
    canvas.restoreState()


def key_facts_table(styles):
    rows = [
        ("架构", "RK3588 AMP：Linux 7 核 + RT-Thread 独占 CPU_l3"),
        ("RT 固件", "FIT 镜像 amp.img，仅包含 amp3"),
        ("加载区域", "0x01800000，保留 8 MiB"),
        ("共享内存", "0x07800000，大小 4 MiB"),
        ("通信协议", "magic/version/seq/ack/heartbeat/boot_count"),
        ("RT 外设", "CAN1、UART1、急停 GPIO、UART3 MSH"),
        ("运动容差", "高度 ±0.1 mm；转盘 ±0.3°；Pan/Tilt ±0.5°"),
        ("验收固件", "SHA256 edbee99e...47617bd"),
    ]
    data = [
        [Paragraph(label, styles["table_label"]), Paragraph(inline_markup(value), styles["table_value"])]
        for label, value in rows
    ]
    table = Table(data, colWidths=[1.55 * inch, 4.95 * inch], hAlign="LEFT")
    table.setStyle(
        TableStyle(
            [
                ("BACKGROUND", (0, 0), (0, -1), LIGHT_FILL),
                ("GRID", (0, 0), (-1, -1), 0.45, colors.HexColor("#AEB8C4")),
                ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
                ("LEFTPADDING", (0, 0), (-1, -1), 8),
                ("RIGHTPADDING", (0, 0), (-1, -1), 8),
                ("TOPPADDING", (0, 0), (-1, -1), 6),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 6),
            ]
        )
    )
    return table


def build_story(styles):
    lines = SOURCE.read_text(encoding="utf-8").splitlines()
    story = []

    story.extend(
        [
            Spacer(1, 1.35 * inch),
            Paragraph("RK3588 AMP / RT-Thread", ParagraphStyle("Kicker", fontName=FONT_BOLD, fontSize=12, textColor=GOLD, alignment=TA_CENTER, spaceAfter=16)),
            Paragraph("现场实测答辩问答", ParagraphStyle("Title", fontName=FONT_BOLD, fontSize=29, leading=36, textColor=NAVY, alignment=TA_CENTER, spaceAfter=10, wordWrap="CJK")),
            Paragraph("家具关键尺寸检测与三维数据采集系统", ParagraphStyle("Subtitle", fontName=FONT_BODY, fontSize=15, leading=21, textColor=DARK_BLUE, alignment=TA_CENTER, spaceAfter=24, wordWrap="CJK")),
            Paragraph("Linux 负责视觉与交互  |  RT-Thread 负责实时运动与安全", ParagraphStyle("CoverLine", fontName=FONT_BODY, fontSize=10.5, textColor=GRAY, alignment=TA_CENTER, spaceAfter=2)),
            Spacer(1, 2.4 * inch),
            Paragraph("现场实测版  |  2026 年 7 月", ParagraphStyle("Edition", fontName=FONT_BODY, fontSize=10, textColor=GRAY, alignment=TA_CENTER)),
            PageBreak(),
            Paragraph("AMP 参数速查", styles["h1"]),
            key_facts_table(styles),
            Spacer(1, 12),
        ]
    )
    callout = Table(
        [[Paragraph(f'<font name="{FONT_BOLD}">建议先背熟</font>  一分钟项目介绍、AMP 部署五步、共享内存一致性、行业价值、四角采集握手和职责边界。', styles["callout"])]],
        colWidths=[6.5 * inch],
    )
    callout.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), CALLOUT_FILL), ("BOX", (0, 0), (-1, -1), 0.5, colors.HexColor("#B7C2CF")), ("LEFTPADDING", (0, 0), (-1, -1), 10), ("RIGHTPADDING", (0, 0), (-1, -1), 10), ("TOPPADDING", (0, 0), (-1, -1), 9), ("BOTTOMPADDING", (0, 0), (-1, -1), 9)]))
    story.extend([callout, Spacer(1, 10), Paragraph("章节索引", styles["h1"])])
    for line in lines:
        if line.startswith("## "):
            story.append(Paragraph("•  " + inline_markup(line[3:].strip()), styles["toc"]))
    story.append(PageBreak())

    paragraph_buffer = []
    skip_title = True

    def flush():
        nonlocal paragraph_buffer
        if paragraph_buffer:
            text = " ".join(x.strip() for x in paragraph_buffer).strip()
            paragraph_buffer = []
            if text:
                story.append(Paragraph(inline_markup(text), styles["body"]))

    for raw in lines:
        line = raw.rstrip()
        if line.startswith("# ") and skip_title:
            skip_title = False
            continue
        if not line.strip():
            flush()
            continue
        if line.startswith("## "):
            flush()
            story.append(CondPageBreak(1.25 * inch))
            story.append(Paragraph(inline_markup(line[3:].strip()), styles["h1"]))
            continue
        if line.startswith("### "):
            flush()
            story.append(Paragraph(inline_markup(line[4:].strip()), styles["h2"]))
            continue
        numbered = re.match(r"^(\d+)\.\s+(.*)$", line)
        if numbered:
            flush()
            story.append(Paragraph(inline_markup(numbered.group(2)), styles["bullet"], bulletText=numbered.group(1) + "."))
            continue
        if line.startswith("- "):
            flush()
            story.append(Paragraph(inline_markup(line[2:].strip()), styles["bullet"], bulletText="•"))
            continue
        if line.startswith("> "):
            flush()
            box = Table([[Paragraph(inline_markup(line[2:].strip()), styles["callout"])]], colWidths=[6.5 * inch])
            box.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), CALLOUT_FILL), ("BOX", (0, 0), (-1, -1), 0.5, colors.HexColor("#B7C2CF")), ("LEFTPADDING", (0, 0), (-1, -1), 10), ("RIGHTPADDING", (0, 0), (-1, -1), 10), ("TOPPADDING", (0, 0), (-1, -1), 8), ("BOTTOMPADDING", (0, 0), (-1, -1), 8)]))
            story.append(box)
            continue
        paragraph_buffer.append(line)
    flush()
    return story


def main():
    register_fonts()
    styles = build_styles()
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    doc = SimpleDocTemplate(
        str(OUTPUT),
        pagesize=letter,
        leftMargin=inch,
        rightMargin=inch,
        topMargin=0.82 * inch,
        bottomMargin=0.78 * inch,
        title="RK3588 AMP RT-Thread 现场实测答辩问答",
        author="项目组",
        subject="家具关键尺寸检测与三维数据采集系统",
    )
    doc.build(build_story(styles), onFirstPage=draw_header_footer, onLaterPages=draw_header_footer)
    print(OUTPUT)


if __name__ == "__main__":
    main()
