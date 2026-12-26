import html
import os
import re
import sys
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from reportlab.platypus import (
    HRFlowable,
    Paragraph,
    SimpleDocTemplate,
    Spacer,
    Table,
    TableStyle,
)

FONT_DIR = "/usr/share/fonts/truetype/dejavu/"
pdfmetrics.registerFont(TTFont("DejaVuSans", os.path.join(FONT_DIR, "DejaVuSans.ttf")))
pdfmetrics.registerFont(TTFont("DejaVuSans-Bold", os.path.join(FONT_DIR, "DejaVuSans-Bold.ttf")))
pdfmetrics.registerFont(TTFont("DejaVuSans-Oblique", os.path.join(FONT_DIR, "DejaVuSans-Oblique.ttf")))
pdfmetrics.registerFont(
    TTFont("DejaVuSans-BoldOblique", os.path.join(FONT_DIR, "DejaVuSans-BoldOblique.ttf"))
)
pdfmetrics.registerFontFamily(
    "DejaVuSans",
    normal="DejaVuSans",
    bold="DejaVuSans-Bold",
    italic="DejaVuSans-Oblique",
    boldItalic="DejaVuSans-BoldOblique",
)


class NumberedCanvas(canvas.Canvas):
    footer_label = "NKÜ Bilgisayar Mühendisliği | Bitirme Projesi İlerleme Raporu 2 – Alpagut"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._saved_page_states = []

    def showPage(self):
        self._saved_page_states.append(dict(self.__dict__))
        self._startPage()

    def save(self):
        page_count = len(self._saved_page_states)
        for state in self._saved_page_states:
            self.__dict__.update(state)
            self._draw_footer(page_count)
            canvas.Canvas.showPage(self)
        canvas.Canvas.save(self)

    def _draw_footer(self, page_count):
        self.saveState()
        self.setFont("DejaVuSans", 7.5)
        self.setFillColor(colors.HexColor("#555555"))
        self.drawString(
            12 * mm,
            8 * mm,
            self.footer_label,
        )
        self.drawRightString(A4[0] - 12 * mm, 8 * mm, f"Sayfa {self._pageNumber} / {page_count}")
        self.setStrokeColor(colors.HexColor("#D0D7DE"))
        self.setLineWidth(0.5)
        self.line(12 * mm, 11 * mm, A4[0] - 12 * mm, 11 * mm)
        self.restoreState()


def md_inline_to_rml(text: str, in_header: bool = False) -> str:
    """Convert inline markdown (**bold**, *italic*, `code`) into ReportLab markup."""
    # Extract inline code spans first so asterisks inside code stay literal
    code_spans = []
    code_color = "#FFFFFF" if in_header else "#0D3B66"

    def _save_code(match):
        idx = len(code_spans)
        escaped = html.escape(match.group(1))
        code_spans.append(f'<font name="DejaVuSans" size="7.0" color="{code_color}"><b>{escaped}</b></font>')
        return f"\x00CODE{idx}\x00"

    text = re.sub(r"`([^`]+)`", _save_code, text)
    text = html.escape(text)

    # Bold then italic
    text = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", text)
    text = re.sub(r"(?<!\*)\*(?!\*)(.+?)(?<!\*)\*(?!\*)", r"<i>\1</i>", text)

    for idx, span in enumerate(code_spans):
        text = text.replace(f"\x00CODE{idx}\x00", span)
    return text


def is_table_separator(line: str) -> bool:
    stripped = line.strip()
    if not stripped.startswith("|"):
        return False
    cells = [c.strip() for c in stripped.strip("|").split("|")]
    return all(re.fullmatch(r":?-{2,}:?", c) for c in cells if c != "")


def parse_table_row(line: str):
    return [c.strip() for c in line.strip().strip("|").split("|")]


def compute_col_widths(rows, total_width):
    ncols = len(rows[0])
    if ncols == 2 and rows[0][0].startswith("Rapor No"):
        return [total_width * 0.28, total_width * 0.72]
    if ncols == 2 and "Başlık" not in rows[0][0]:
        # Key-value header table
        c0 = max(len(re.sub(r"[*`]", "", r[0])) for r in rows)
        w0 = min(max(32 * mm, (c0 + 2) * 1.9 * mm), 46 * mm)
        return [w0, total_width - w0]

    # Measure stripped character widths with slight extra weight for header
    scores = []
    for col_idx in range(ncols):
        lengths = []
        for r_idx, row in enumerate(rows):
            cell = row[col_idx] if col_idx < len(row) else ""
            plain = re.sub(r"[*`]", "", cell)
            # Split long strings so average/90p length drives width reasonably
            weight = len(plain) * (1.15 if r_idx == 0 else 1.0)
            lengths.append(weight)
        # Blend max and mean length so 1 long note doesn't starve numeric cols
        lengths.sort()
        p80 = lengths[int(0.85 * (len(lengths) - 1))]
        score = max(p80, 6.0)
        scores.append(score)

    raw = [total_width * (s / sum(scores)) for s in scores]
    min_w = 15 * mm if ncols >= 7 else 18 * mm
    widths = [max(min_w, w) for w in raw]
    # Ensure date columns in 3-col (Git) and 4-col (Gantt) tables never wrap a single digit
    if ncols == 3 and rows[0][0].strip() == "Tarih":
        widths[0] = max(widths[0], 23 * mm)
    if ncols == 4 and "Planlanan" in rows[0][1]:
        widths[1] = max(widths[1], 23 * mm)
        widths[2] = max(widths[2], 23 * mm)
    scale = total_width / sum(widths)
    return [w * scale for w in widths]


def build_table(rows, styles, available_width):
    header_row = rows[0]
    body_rows = rows[1:]
    ncols = len(header_row)

    # First metadata table uses custom clean styling
    is_meta_table = ncols == 2 and (header_row[0].startswith("Rapor No") or "Bilgi Alanı" in header_row[0])
    cell_font = 6.7 if ncols >= 7 else (7.1 if ncols >= 5 else 7.5)
    hdr_font = 6.8 if ncols >= 7 else 7.4

    cell_style = ParagraphStyle(
        f"TC_{ncols}",
        fontName="DejaVuSans",
        fontSize=cell_font,
        leading=cell_font + 2.2,
        textColor=colors.HexColor("#24292F"),
        alignment=1 if ncols >= 5 else 0,
    )
    cell_left = ParagraphStyle(
        f"TCL_{ncols}",
        parent=cell_style,
        alignment=0,
    )
    hdr_style = ParagraphStyle(
        f"TH_{ncols}",
        fontName="DejaVuSans-Bold",
        fontSize=hdr_font,
        leading=hdr_font + 2.2,
        textColor=colors.white,
        alignment=1 if ncols >= 5 else 0,
    )

    table_data = []
    if is_meta_table:
        for row in rows:
            table_data.append(
                [
                    Paragraph(md_inline_to_rml(row[0]), styles["meta_key"]),
                    Paragraph(md_inline_to_rml(row[1]), styles["meta_val"]),
                ]
            )
    else:
        table_data.append([Paragraph(md_inline_to_rml(c, in_header=True), hdr_style) for c in header_row])
        for row in body_rows:
            p_row = []
            for idx in range(ncols):
                txt = row[idx] if idx < len(row) else ""
                st = cell_left if (idx == 0 or (idx == ncols - 1 and len(txt) > 32)) else cell_style
                p_row.append(Paragraph(md_inline_to_rml(txt), st))
            table_data.append(p_row)

    col_widths = compute_col_widths(rows, available_width)
    tbl = Table(table_data, colWidths=col_widths, repeatRows=0 if is_meta_table else 1)

    if is_meta_table:
        tbl.setStyle(
            TableStyle(
                [
                    ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#E8EFF7")),
                    ("BACKGROUND", (0, 1), (0, -1), colors.HexColor("#F4F7FA")),
                    ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
                    ("INNERGRID", (0, 0), (-1, -1), 0.5, colors.HexColor("#C5D1DE")),
                    ("BOX", (0, 0), (-1, -1), 0.9, colors.HexColor("#0D3B66")),
                    ("TOPPADDING", (0, 0), (-1, -1), 3.5),
                    ("BOTTOMPADDING", (0, 0), (-1, -1), 3.5),
                    ("LEFTPADDING", (0, 0), (-1, -1), 5),
                    ("RIGHTPADDING", (0, 0), (-1, -1), 5),
                ]
            )
        )
    else:
        tbl.setStyle(
            TableStyle(
                [
                    ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#0D3B66")),
                    ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
                    ("INNERGRID", (0, 0), (-1, -1), 0.45, colors.HexColor("#D0D7DE")),
                    ("BOX", (0, 0), (-1, -1), 0.8, colors.HexColor("#0D3B66")),
                    ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor("#F7F9FB")]),
                    ("TOPPADDING", (0, 0), (-1, -1), 2.5),
                    ("BOTTOMPADDING", (0, 0), (-1, -1), 2.5),
                    ("LEFTPADDING", (0, 0), (-1, -1), 3.2),
                    ("RIGHTPADDING", (0, 0), (-1, -1), 3.2),
                ]
            )
        )
    return tbl


def create_pdf_from_markdown(md_path: str, pdf_path: str):
    with open(md_path, "r", encoding="utf-8") as fh:
        lines = [line.rstrip("\n") for line in fh]

    margin = 12 * mm
    available_width = A4[0] - 2 * margin
    doc = SimpleDocTemplate(
        pdf_path,
        pagesize=A4,
        leftMargin=margin,
        rightMargin=margin,
        topMargin=12 * mm,
        bottomMargin=15 * mm,
    )

    styles = {
        "title": ParagraphStyle(
            "DocTitle",
            fontName="DejaVuSans-Bold",
            fontSize=13.5,
            leading=17,
            alignment=1,
            textColor=colors.HexColor("#0D3B66"),
            spaceAfter=4,
        ),
        "h3": ParagraphStyle(
            "H3",
            fontName="DejaVuSans-Bold",
            fontSize=9.8,
            leading=13,
            textColor=colors.HexColor("#0D3B66"),
            spaceBefore=6,
            spaceAfter=2,
            keepWithNext=True,
        ),
        "body": ParagraphStyle(
            "Body",
            fontName="DejaVuSans",
            fontSize=8.0,
            leading=11.0,
            textColor=colors.HexColor("#24292F"),
            spaceAfter=2.5,
        ),
        "instr": ParagraphStyle(
            "Instr",
            fontName="DejaVuSans-Oblique",
            fontSize=7.4,
            leading=10.0,
            textColor=colors.HexColor("#57606A"),
            spaceAfter=3,
        ),
        "bullet": ParagraphStyle(
            "Bullet",
            fontName="DejaVuSans",
            fontSize=7.8,
            leading=10.8,
            leftIndent=10,
            firstLineIndent=-7,
            textColor=colors.HexColor("#24292F"),
            spaceAfter=2,
        ),
        "meta_key": ParagraphStyle(
            "MetaKey",
            fontName="DejaVuSans-Bold",
            fontSize=8.0,
            leading=10.5,
            textColor=colors.HexColor("#0D3B66"),
        ),
        "meta_val": ParagraphStyle(
            "MetaVal",
            fontName="DejaVuSans",
            fontSize=8.0,
            leading=10.5,
            textColor=colors.HexColor("#1F2328"),
        ),
    }

    story = []
    i = 0
    first_instruction_seen = set()

    while i < len(lines):
        raw_line = lines[i]
        line = raw_line.strip()

        if not line:
            i += 1
            continue

        if line == "---":
            story.append(Spacer(1, 1.5 * mm))
            story.append(HRFlowable(width="100%", thickness=0.7, color=colors.HexColor("#D0D7DE")))
            story.append(Spacer(1, 1.5 * mm))
            i += 1
            continue

        if line.startswith("# "):
            story.append(Paragraph(md_inline_to_rml(line[2:].strip()), styles["title"]))
            story.append(Spacer(1, 2 * mm))
            i += 1
            continue

        if line.startswith("### "):
            sec_title = line[4:].strip()
            story.append(Paragraph(md_inline_to_rml(sec_title), styles["h3"]))
            first_instruction_seen.add(len(story))
            i += 1
            continue

        # Markdown table block
        if line.startswith("|") and i + 1 < len(lines) and is_table_separator(lines[i + 1]):
            rows = [parse_table_row(line)]
            i += 2  # skip header + separator
            while i < len(lines) and lines[i].strip().startswith("|"):
                rows.append(parse_table_row(lines[i]))
                i += 1
            story.append(Spacer(1, 1.2 * mm))
            story.append(build_table(rows, styles, available_width))
            story.append(Spacer(1, 2.2 * mm))
            continue

        # Checkbox list items
        if line.startswith("- ["):
            txt = line.replace("- [ ]", "☐").replace("- [x]", "☑")
            story.append(Paragraph(md_inline_to_rml(txt), styles["bullet"]))
            i += 1
            continue

        # Bullet / numbered list items
        if re.match(r"^(\d+\.\s+|-\s+)", line):
            leading_indent = len(raw_line) - len(raw_line.lstrip(" "))
            indent_mm = 4 + min(leading_indent, 6) * 1.4
            bstyle = ParagraphStyle(
                f"BL_{indent_mm}",
                parent=styles["bullet"],
                leftIndent=indent_mm * mm,
                firstLineIndent=-3.2 * mm,
            )
            if line.startswith("- "):
                content = "• " + line[2:].strip()
            else:
                content = line
            story.append(Paragraph(md_inline_to_rml(content), bstyle))
            i += 1
            continue

        # Italic instruction right below section header
        if (
            len(story) in first_instruction_seen
            and line.startswith("*")
            and line.endswith("*")
            and not line.startswith("**")
        ):
            story.append(Paragraph(md_inline_to_rml(line.strip("*")), styles["instr"]))
            i += 1
            continue

        # Regular paragraph
        story.append(Paragraph(md_inline_to_rml(line), styles["body"]))
        i += 1

    if "BILGI_FORMU" in os.path.basename(md_path).upper():
        NumberedCanvas.footer_label = "NKÜ Bilgisayar Mühendisliği | Bitirme Projesi Bilgi Formu – Alpagut"
    else:
        NumberedCanvas.footer_label = "NKÜ Bilgisayar Mühendisliği | Bitirme Projesi İlerleme Raporu 2 – Alpagut"

    doc.build(story, canvasmaker=NumberedCanvas)
    print(f"[BASARILI] PDF olusturuldu: {pdf_path}")


if __name__ == "__main__":
    md_in = sys.argv[1] if len(sys.argv) > 1 else "ILERLEME_RAPORU_2.md"
    pdf_out = sys.argv[2] if len(sys.argv) > 2 else "ILERLEME_RAPORU_2.pdf"
    create_pdf_from_markdown(md_in, pdf_out)
