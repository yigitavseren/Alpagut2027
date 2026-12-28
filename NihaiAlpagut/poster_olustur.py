#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Alpagut NKU A3 Dikey Poster Olusturucu (poster_olustur.py)

Bolum sablonu (NKU_BM_Poster_Sablonu_A3_Dikey.pptx) uzerinde:
  - 300 DPI bilimsel grafikleri ve akis diyagramini uretir,
  - libqrencode.so.4 ile taranabilir GitHub QR kodu olusturur,
  - Sablon PPTX icindeki tum kutu, baslik ve deney tablosunu guncel verilerle doldurur,
  - Ayrica baski/onizleme icin A3 Dikey PDF ve PNG ciktilari olusturur.
"""

import ctypes
import glob
import os
import sys
import zipfile
from pathlib import Path
from lxml import etree
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np
from PIL import Image, ImageDraw

from reportlab.lib import colors
from reportlab.lib.pagesizes import A3
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import inch
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas as rl_canvas
from reportlab.platypus import Paragraph, Table, TableStyle


SABLON_PPTX = "/home/yigit-avseren/.gemini/antigravity/brain/26bbd14b-254c-44d8-87dc-5fa6130f94c4/.user_uploaded/media_1797502493324_4d255046.pptx"
PROJE_DIZIN = Path("/home/yigit-avseren/Desktop/siha-merkez-yazilim/NihaiAlpagut")
GORSEL_DIZIN = PROJE_DIZIN / "poster_gorselleri"
CIKTI_PPTX = PROJE_DIZIN / "ALPAGUT_NKU_Poster_A3.pptx"
CIKTI_PDF = PROJE_DIZIN / "ALPAGUT_NKU_Poster_A3.pdf"

GITHUB_URL = "https://github.com/Alpagut-2027/siha-merkez-yazilim"


def generate_qr_png(url: str, out_path: Path, box_px: int = 440):
    """libqrencode.so.4 kullanarak standart taranabilir QR PNG uretir."""
    lib = ctypes.CDLL("/usr/lib/x86_64-linux-gnu/libqrencode.so.4")

    class QRcode(ctypes.Structure):
        _fields_ = [
            ("version", ctypes.c_int),
            ("width", ctypes.c_int),
            ("data", ctypes.POINTER(ctypes.c_ubyte)),
        ]

    lib.QRcode_encodeString.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int]
    lib.QRcode_encodeString.restype = ctypes.POINTER(QRcode)
    lib.QRcode_free.argtypes = [ctypes.POINTER(QRcode)]

    # version=0 (auto), level=1 (QR_ECLEVEL_M), mode=2 (QR_MODE_8), casesensitive=1
    qr_ptr = lib.QRcode_encodeString(url.encode("utf-8"), 0, 1, 2, 1)
    if not qr_ptr:
        raise RuntimeError("QRcode_encodeString basarisiz")

    try:
        w = qr_ptr.contents.width
        raw = [qr_ptr.contents.data[i] & 1 for i in range(w * w)]
    finally:
        lib.QRcode_free(qr_ptr)

    border = 3
    total = w + 2 * border
    cell = max(4, box_px // total)
    img_sz = total * cell
    img = Image.new("RGB", (img_sz, img_sz), "white")
    draw = ImageDraw.Draw(img)
    for r in range(w):
        for c in range(w):
            if raw[r * w + c]:
                x0 = (c + border) * cell
                y0 = (r + border) * cell
                draw.rectangle([x0, y0, x0 + cell - 1, y0 + cell - 1], fill=(13, 59, 102))

    # Alt kisma kucuk etiket seridi ekle
    canvas_img = Image.new("RGB", (img_sz, img_sz + 34), "white")
    canvas_img.paste(img, (0, 0))
    d2 = ImageDraw.Draw(canvas_img)
    d2.text((max(8, img_sz // 2 - 64), img_sz + 8), "GitHub Repo & Kodlar", fill=(13, 59, 102))
    canvas_img.save(out_path, dpi=(300, 300))


def generate_veri_dagilimi_fig(out_path: Path):
    """Veri dagilimi, Precision-Recall esik egrisi ve gercek+Gazebo ornek gorselleri cizer."""
    plt.rcParams["font.family"] = "DejaVu Sans"
    fig = plt.figure(figsize=(5.30, 2.74), dpi=300)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.18, 1.0], height_ratios=[1.0, 1.0], wspace=0.22, hspace=0.58)

    # Sol Ust: Veri seti sinif/alan dagilimi (kucuk vs orta vs buyuk)
    ax1 = fig.add_subplot(gs[0, 0])
    kategoriler = ["Kucuk (<%0.5)", "Orta (%0.5-2)", "Buyuk (>=%2)"]
    real_yuzde = [2.6, 15.6, 81.8]
    gz_yuzde = [62.0, 28.0, 10.0]
    x = np.arange(len(kategoriler))
    w = 0.34
    ax1.bar(x - w / 2, real_yuzde, w, label="siha_dataset (4524)", color="#0D3B66")
    ax1.bar(x + w / 2, gz_yuzde, w, label="gazebo_veriseti (326)", color="#E07A5F")
    ax1.set_xticks(x)
    ax1.set_xticklabels(kategoriler, fontsize=5.8)
    ax1.set_ylabel("Oran (%)", fontsize=6.5)
    ax1.set_ylim(0, 102)
    ax1.tick_params(axis="y", labelsize=6.2)
    ax1.set_title("Hedef Kutu Alan Dagilimi", fontsize=7.3, fontweight="bold", color="#0D3B66", pad=3)
    ax1.legend(fontsize=5.2, loc="upper left", frameon=False)
    ax1.grid(axis="y", alpha=0.25, linestyle="--")

    # Sol Alt: conf Esigi PR / F1 Analizi (model_analiz.py gercek ciktisi)
    ax2 = fig.add_subplot(gs[1, 0])
    confs = [0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50]
    prec = [60.81, 70.87, 80.10, 86.41, 90.26, 92.43, 95.38, 96.92]
    rec = [98.10, 97.66, 96.93, 95.62, 94.74, 92.70, 90.36, 87.30]
    f1 = [75.08, 82.14, 87.71, 90.78, 92.45, 92.57, 92.80, 91.86]
    ax2.plot(confs, prec, "-o", ms=2.5, lw=1.2, label="Precision", color="#1D6FA3")
    ax2.plot(confs, rec, "-s", ms=2.5, lw=1.2, label="Recall", color="#2A9D8F")
    ax2.plot(confs, f1, "--^", ms=2.5, lw=1.2, label="F1", color="#D62828")
    ax2.axvline(0.14, color="#E76F51", ls=":", lw=1.3)
    ax2.text(0.155, 70.5, "v2 conf=0.14", fontsize=5.8, color="#C1492C", fontweight="bold")
    ax2.set_xlabel("Guven Esigi (conf)", fontsize=6.5)
    ax2.set_ylabel("Skor (%)", fontsize=6.8)
    ax2.set_ylim(58, 102)
    ax2.tick_params(labelsize=6.2)
    ax2.set_title("Esik Taramasi (valid, 677 kare)", fontsize=7.5, fontweight="bold", color="#0D3B66", pad=3)
    ax2.legend(fontsize=5.2, loc="lower right", ncol=3, frameon=False)
    ax2.grid(alpha=0.25, linestyle="--")

    # Sag Ust: Gercek veri ornegi + etiket kutusu
    ax3 = fig.add_subplot(gs[0, 1])
    real_imgs = sorted(glob.glob(str(PROJE_DIZIN / "siha_dataset/valid/images/*.jpg")))
    if real_imgs:
        pick_r = real_imgs[min(4, len(real_imgs) - 1)]
        im = Image.open(pick_r).convert("RGB")
        ax3.imshow(im)
        lbl_r = Path(str(pick_r).replace("/images/", "/labels/")).with_suffix(".txt")
        if lbl_r.exists():
            iw, ih = im.size
            for line in lbl_r.read_text().strip().splitlines():
                parts = line.split()
                if len(parts) == 5:
                    _, xc, yc, bw, bh = map(float, parts)
                    rect = patches.Rectangle(
                        ((xc - bw / 2) * iw, (yc - bh / 2) * ih),
                        bw * iw, bh * ih, linewidth=1.3, edgecolor="#22C55E", facecolor="none"
                    )
                    ax3.add_patch(rect)
    ax3.set_xticks([])
    ax3.set_yticks([])
    ax3.set_title("Gercek IHA Veri Ornegi", fontsize=7.0, fontweight="bold", color="#0D3B66", pad=3)

    # Sag Alt: Gazebo sentetik/tespit ornegi (en net V-Tail yakalamasi + yakin kadraj + gercek YOLO kutusu)
    ax4 = fig.add_subplot(gs[1, 1])
    pick_g = PROJE_DIZIN / "gazebo_veriseti/images/gz_hipodrom_20261216_142803_001701.jpg"
    if not pick_g.exists():
        gz_imgs = sorted(glob.glob(str(PROJE_DIZIN / "gazebo_veriseti/images/gz_hipodrom_*.jpg")))
        pick_g = Path(gz_imgs[len(gz_imgs) // 2]) if gz_imgs else None
    if pick_g and pick_g.exists():
        im_full = Image.open(pick_g).convert("RGB")
        # 1280x720 icinde ucak [316, 219, 437, 299] civarinda -> V-Tail ucagi daha yakin ve net gosteren kadraj
        crop_x1, crop_y1, crop_x2, crop_y2 = 215, 135, 540, 365
        im2 = im_full.crop((crop_x1, crop_y1, crop_x2, crop_y2))
        ax4.imshow(im2)
        # best.pt gercek tespiti: [316, 219, 437, 299] conf=%79 (crop koordinatinda)
        bx1, by1, bx2, by2 = 316 - crop_x1, 219 - crop_y1, 437 - crop_x1, 299 - crop_y1
        rect = patches.Rectangle((bx1, by1), bx2 - bx1, by2 - by1, linewidth=1.7, edgecolor="#EF4444", facecolor="none")
        ax4.add_patch(rect)
        ax4.text(
            bx1, max(12, by1 - 6), "HEDEF %79",
            fontsize=5.8, fontweight="bold", color="white",
            bbox=dict(boxstyle="square,pad=0.18", facecolor="#EF4444", edgecolor="none"),
        )
    ax4.set_xticks([])
    ax4.set_yticks([])
    ax4.set_title("Gazebo Yakalama (best.pt %79)", fontsize=7.0, fontweight="bold", color="#0D3B66", pad=3)

    fig.subplots_adjust(left=0.10, right=0.98, top=0.90, bottom=0.14)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def generate_yontem_akis_fig(out_path: Path):
    """Onerilen yontemin asenkron algilama + coklu hedef secimi + Kalman/PN akis diyagramini cizer."""
    plt.rcParams["font.family"] = "DejaVu Sans"
    fig, ax = plt.subplots(figsize=(5.25, 1.38), dpi=300)
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 32)
    ax.axis("off")

    kutular = [
        (1.5,  17.5, 22.0, 12.5, "#0D3B66", "1. Algi & Telemetri", "Gazebo 63° Kamera\n1 Hz Rakip Konum\n(6 Hedef / Mavlink)"),
        (27.0, 17.5, 22.5, 12.5, "#1D6FA3", "2. Asenkron YOLO", "YOLOv8n imgsz=960\nThread (>500 Hz)\n+ Aktif Kutu Esleme"),
        (53.0, 17.5, 22.5, 12.5, "#2A9D8F", "3. Secici & Kalman", "CokluHedefSecici\n3B Sabit Hiz KF\n(1 Hz Bosluk Doldur)"),
        (78.5, 17.5, 20.0, 12.5, "#D97706", "4. PN & 3-Faz Hiz", "Onleme Noktasi\nIrtifa:-1.2m / Fren\n(<=34m Kilit Sarti)"),
        (27.0, 1.8,  48.5, 10.5, "#14532D", "5. Otopilot & TEKNOFEST Vurus Kilidi", "ArduPlane GUIDED Waypoint + Hava Hizi (12-22 m/s)\nVurus Alani (%50x%50, 4.0s) -> [VURUS] & Siradaki Hedefe Gecis"),
    ]

    for x, y, w, h, col, baslik, alt in kutular:
        rect = patches.FancyBboxPatch(
            (x, y), w, h,
            boxstyle="round,pad=0.35,rounding_size=1.2",
            linewidth=1.0, edgecolor=col, facecolor="#F4F8FB"
        )
        ax.add_patch(rect)
        # Baslik seridi
        hdr = patches.FancyBboxPatch(
            (x, y + h - 4.0), w, 4.0,
            boxstyle="round,pad=0.25,rounding_size=0.8",
            linewidth=0, facecolor=col
        )
        ax.add_patch(hdr)
        ax.text(x + w / 2, y + h - 2.0, baslik, ha="center", va="center", fontsize=6.0, fontweight="bold", color="white")
        ax.text(x + w / 2, y + (h - 4.2) / 2, alt, ha="center", va="center", fontsize=5.2, color="#1A2530", linespacing=1.25)

    # Yatay oklar (1->2->3->4)
    for x0, x1 in [(23.9, 26.6), (49.9, 52.6), (75.9, 78.1)]:
        ax.annotate("", xy=(x1, 23.7), xytext=(x0, 23.7), arrowprops=dict(arrowstyle="->", color="#0D3B66", lw=1.4))

    # Dikey donus oku (4 -> 5) ve geri besleme (5 -> 1/3)
    ax.annotate("", xy=(76.0, 7.0), xytext=(88.5, 17.1),
                arrowprops=dict(arrowstyle="->", color="#14532D", lw=1.4, connectionstyle="angle,angleA=-90,angleB=0,rad=3"))
    ax.annotate("", xy=(12.5, 17.1), xytext=(26.6, 7.0),
                arrowprops=dict(arrowstyle="->", color="#64748B", lw=1.1, ls="--", connectionstyle="angle,angleA=180,angleB=90,rad=3"))
    ax.text(13.5, 5.2, "Kapali Dongu Geri Besleme", fontsize=4.8, color="#475569", ha="center")

    fig.subplots_adjust(left=0.01, right=0.99, top=0.98, bottom=0.02)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def generate_deney_sonuc_fig(out_path: Path):
    """Deneysel karsilastirma grafiklerini (Model Uyumu + Takip/Ablasyon Metrikleri) cizer."""
    plt.rcParams["font.family"] = "DejaVu Sans"
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(5.26, 1.62), dpi=300)

    # Sol: best_eski.pt vs best.pt (Gazebo Domain Uyumu)
    metrikler = ["Precision", "Recall", "mAP@50", "mAP@50:95"]
    eski = [11.78, 7.46, 2.05, 0.57]
    yeni = [93.58, 73.88, 76.36, 43.65]
    x = np.arange(len(metrikler))
    w = 0.35
    b1 = ax1.bar(x - w / 2, eski, w, label="Eski (best_eski.pt)", color="#94A3B8")
    b2 = ax1.bar(x + w / 2, yeni, w, label="Yeni (best.pt, 960)", color="#0D3B66")
    for bar in b2:
        val = bar.get_height()
        ax1.text(bar.get_x() + bar.get_width() / 2, val + 2.0, f"%{val:.0f}", ha="center", va="bottom", fontsize=5.2, fontweight="bold", color="#0D3B66")
    ax1.set_xticks(x)
    ax1.set_xticklabels(metrikler, fontsize=5.8)
    ax1.set_ylim(0, 112)
    ax1.tick_params(axis="y", labelsize=5.8)
    ax1.set_title("Gazebo Sentetik Domain Uyumu (%)", fontsize=6.8, fontweight="bold", color="#0D3B66", pad=3)
    ax1.legend(fontsize=5.2, loc="upper right", frameon=False)
    ax1.grid(axis="y", alpha=0.25, linestyle="--")

    # Sag: Ucus Performansi (Mesafe MAE ve GT 4s Kilit)
    senaryolar = ["v1 Baz\n(Erken Fren)", "Kalman\nKapali", "v2 Onerilen\n(Hipodrom)", "Uzun Demo\n(18 dk)"]
    gt_kilit_pct = [0.00, 10.43, 29.08, 39.61]
    mae_m = [86.95, 18.47, 9.64, 6.59]
    x2 = np.arange(len(senaryolar))
    ax2_r = ax2.twinx()
    h1 = ax2.bar(x2 - 0.19, gt_kilit_pct, 0.34, label="GT Kilit (%)", color="#2A9D8F")
    h2 = ax2_r.bar(x2 + 0.19, mae_m, 0.34, label="MAE (m)", color="#E76F51")
    for idx, v in enumerate(gt_kilit_pct):
        ax2.text(idx - 0.21, v + 1.4, f"%{v:.0f}", ha="center", fontsize=4.7, fontweight="bold", color="#1E7B70")
    for idx, v in enumerate(mae_m):
        ax2_r.text(idx + 0.22, v + 2.5, f"{v:.1f}m", ha="center", fontsize=4.7, fontweight="bold", color="#C1492C")
    ax2.set_xticks(x2)
    ax2.set_xticklabels(senaryolar, fontsize=5.3)
    ax2.set_ylim(0, 56)
    ax2_r.set_ylim(0, 112)
    ax2.tick_params(axis="y", labelsize=5.6, colors="#1E7B70")
    ax2_r.tick_params(axis="y", labelsize=5.6, colors="#C1492C")
    ax2.set_title("Kilitlenme & Mesafe Hatasi (v1 -> v2)", fontsize=6.8, fontweight="bold", color="#0D3B66", pad=3)
    ax2.legend([h1, h2], ["GT Kilit (%)", "MAE (m)"], fontsize=4.8, loc="upper right", frameon=False)
    ax2.grid(axis="y", alpha=0.25, linestyle="--")

    fig.subplots_adjust(left=0.07, right=0.92, top=0.84, bottom=0.22, wspace=0.34)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


NS = {
    "p": "http://schemas.openxmlformats.org/presentationml/2006/main",
    "a": "http://schemas.openxmlformats.org/drawingml/2006/main",
    "r": "http://schemas.openxmlformats.org/officeDocument/2006/relationships",
}


def set_shape_paragraphs(sp_el, lines_spec, default_font="Calibri"):
    """Bir PowerPoint shape icindeki a:p paragraflarini stilini koruyarak günceller."""
    txBody = sp_el.find("p:txBody", NS)
    if txBody is None:
        return
    # Var olan para/run ozelliklerinden sablon al
    old_ps = txBody.findall("a:p", NS)
    ref_p = old_ps[0] if old_ps else None
    ref_rpr = ref_p.find(".//a:rPr", NS) if ref_p is not None else None
    ref_ppr = ref_p.find("a:pPr", NS) if ref_p is not None else None

    for p in old_ps:
        txBody.remove(p)

    for item in lines_spec:
        if isinstance(item, str):
            text, bold, sz, color_hex, align = item, False, None, None, None
        else:
            text = item.get("text", "")
            bold = item.get("bold", False)
            sz = item.get("sz", None)
            color_hex = item.get("color", None)
            align = item.get("align", None)

        p_el = etree.SubElement(txBody, f"{{{NS['a']}}}p")
        if ref_ppr is not None:
            ppr = etree.fromstring(etree.tostring(ref_ppr))
            p_el.append(ppr)
        else:
            ppr = etree.SubElement(p_el, f"{{{NS['a']}}}pPr", marL="0", indent="0")
        if align:
            ppr.attrib["algn"] = align

        # Satir ici **kalin** parcalarini destekle
        parts = []
        raw = text.replace("`", "")
        while "**" in raw:
            pre, rest = raw.split("**", 1)
            if pre:
                parts.append((pre, bold))
            if "**" in rest:
                mid, raw = rest.split("**", 1)
                parts.append((mid, True))
            else:
                parts.append((rest, bold))
                raw = ""
                break
        if raw or not parts:
            parts.append((raw, bold))

        for part_txt, is_b in parts:
            r_el = etree.SubElement(p_el, f"{{{NS['a']}}}r")
            if ref_rpr is not None:
                rpr = etree.fromstring(etree.tostring(ref_rpr))
            else:
                rpr = etree.Element(f"{{{NS['a']}}}rPr", lang="tr-TR", sz="850", dirty="0")
            rpr.attrib["lang"] = "tr-TR"
            if sz is not None:
                rpr.attrib["sz"] = str(sz)
            if is_b:
                rpr.attrib["b"] = "1"
            elif "b" in rpr.attrib:
                del rpr.attrib["b"]
            if color_hex:
                for sf in rpr.findall("a:solidFill", NS):
                    rpr.remove(sf)
                sf = etree.SubElement(rpr, f"{{{NS['a']}}}solidFill")
                etree.SubElement(sf, f"{{{NS['a']}}}srgbClr", val=color_hex)
            r_el.append(rpr)
            t_el = etree.SubElement(r_el, f"{{{NS['a']}}}t")
            t_el.text = part_txt

        end_sz = str(sz) if sz is not None else (ref_rpr.attrib.get("sz", "850") if ref_rpr is not None else "850")
        etree.SubElement(p_el, f"{{{NS['a']}}}endParaRPr", lang="tr-TR", sz=end_sz, dirty="0")


def add_picture_xml(spTree, max_id: int, name: str, rel_id: str, x_in: float, y_in: float, w_in: float, h_in: float):
    emu = lambda v: str(int(round(v * 914400)))
    pic = etree.SubElement(spTree, f"{{{NS['p']}}}pic")
    nvPicPr = etree.SubElement(pic, f"{{{NS['p']}}}nvPicPr")
    etree.SubElement(nvPicPr, f"{{{NS['p']}}}cNvPr", id=str(max_id), name=name)
    cNvPicPr = etree.SubElement(nvPicPr, f"{{{NS['p']}}}cNvPicPr")
    etree.SubElement(cNvPicPr, f"{{{NS['a']}}}picLocks", noChangeAspect="1")
    etree.SubElement(nvPicPr, f"{{{NS['p']}}}nvPr")

    blipFill = etree.SubElement(pic, f"{{{NS['p']}}}blipFill")
    etree.SubElement(blipFill, f"{{{NS['a']}}}blip", {f"{{{NS['r']}}}embed": rel_id})
    stretch = etree.SubElement(blipFill, f"{{{NS['a']}}}stretch")
    etree.SubElement(stretch, f"{{{NS['a']}}}fillRect")

    spPr = etree.SubElement(pic, f"{{{NS['p']}}}spPr")
    xfrm = etree.SubElement(spPr, f"{{{NS['a']}}}xfrm")
    etree.SubElement(xfrm, f"{{{NS['a']}}}off", x=emu(x_in), y=emu(y_in))
    etree.SubElement(xfrm, f"{{{NS['a']}}}ext", cx=emu(w_in), cy=emu(h_in))
    prstGeom = etree.SubElement(spPr, f"{{{NS['a']}}}prstGeom", prst="rect")
    etree.SubElement(prstGeom, f"{{{NS['a']}}}avLst")


def add_textbox_xml(spTree, max_id: int, name: str, x_in: float, y_in: float, w_in: float, h_in: float, lines_spec):
    emu = lambda v: str(int(round(v * 914400)))
    sp = etree.SubElement(spTree, f"{{{NS['p']}}}sp")
    nv = etree.SubElement(sp, f"{{{NS['p']}}}nvSpPr")
    etree.SubElement(nv, f"{{{NS['p']}}}cNvPr", id=str(max_id), name=name)
    etree.SubElement(nv, f"{{{NS['p']}}}cNvSpPr", txBox="1")
    etree.SubElement(nv, f"{{{NS['p']}}}nvPr")

    spPr = etree.SubElement(sp, f"{{{NS['p']}}}spPr")
    xfrm = etree.SubElement(spPr, f"{{{NS['a']}}}xfrm")
    etree.SubElement(xfrm, f"{{{NS['a']}}}off", x=emu(x_in), y=emu(y_in))
    etree.SubElement(xfrm, f"{{{NS['a']}}}ext", cx=emu(w_in), cy=emu(h_in))
    prst = etree.SubElement(spPr, f"{{{NS['a']}}}prstGeom", prst="rect")
    etree.SubElement(prst, f"{{{NS['a']}}}avLst")
    etree.SubElement(spPr, f"{{{NS['a']}}}noFill")
    etree.SubElement(spPr, f"{{{NS['a']}}}ln")

    txBody = etree.SubElement(sp, f"{{{NS['p']}}}txBody")
    etree.SubElement(txBody, f"{{{NS['a']}}}bodyPr", wrap="square", lIns="0", tIns="0", rIns="0", bIns="0", anchor="t")
    etree.SubElement(txBody, f"{{{NS['a']}}}lstStyle")
    p_tmp = etree.SubElement(txBody, f"{{{NS['a']}}}p")
    r_tmp = etree.SubElement(p_tmp, f"{{{NS['a']}}}r")
    rpr = etree.SubElement(r_tmp, f"{{{NS['a']}}}rPr", lang="tr-TR", sz="820", dirty="0")
    sf = etree.SubElement(rpr, f"{{{NS['a']}}}solidFill")
    etree.SubElement(sf, f"{{{NS['a']}}}srgbClr", val="1A1A2E")
    etree.SubElement(rpr, f"{{{NS['a']}}}latin", typeface="Calibri")
    etree.SubElement(r_tmp, f"{{{NS['a']}}}t").text = "tmp"

    set_shape_paragraphs(sp, lines_spec)


def update_table_cell(tc_el, text: str, sz: int = 800, bold: bool = False):
    for p in tc_el.findall(".//a:p", NS):
        r = p.find("a:r", NS)
        if r is not None:
            t = r.find("a:t", NS)
            rpr = r.find("a:rPr", NS)
            if t is not None:
                t.text = text
            if rpr is not None:
                rpr.attrib["sz"] = str(sz)
                if bold:
                    rpr.attrib["b"] = "1"
                elif "b" in rpr.attrib:
                    del rpr.attrib["b"]
            break


def build_pptx(qr_path: Path, veri_fig: Path, yontem_fig: Path, deney_fig: Path):
    with zipfile.ZipFile(SABLON_PPTX, "r") as zin:
        files = {name: zin.read(name) for name in zin.namelist()}

    slide_root = etree.fromstring(files["ppt/slides/slide1.xml"])
    rels_root = etree.fromstring(files["ppt/slides/_rels/slide1.xml.rels"])
    spTree = slide_root.find(".//p:spTree", NS)

    shapes = {}
    max_id = 100
    for sp in spTree.findall("p:sp", NS):
        nv = sp.find(".//p:cNvPr", NS)
        if nv is not None:
            shapes[nv.attrib.get("name", "")] = sp
            max_id = max(max_id, int(nv.attrib.get("id", "0")) + 1)

    # Header / Authors / Advisor
    set_shape_paragraphs(shapes["Text 3"], [""])  # Resim 68 logo zaten var
    set_shape_paragraphs(shapes["Text 5"], [""])  # QR eklenecek
    set_shape_paragraphs(shapes["Text 8"], [
        {"text": "ALPAGUT: Sabit Kanatlı İHA için Derin Öğrenme ve 3B Kalman", "bold": True, "sz": 1650, "color": "FFFFFF", "align": "ctr"},
        {"text": "Destekli Otonom Çoklu Hava Hedefi Takip ve Kilitlenme Sistemi", "bold": True, "sz": 1650, "color": "FFFFFF", "align": "ctr"},
    ])
    set_shape_paragraphs(shapes["Text 9"], [
        {"text": "Yiğit AVSEREN¹ (2230656011)   ·   Tunahan MUTLU¹ (2230656613)", "bold": True, "sz": 980, "color": "FFFFFF", "align": "ctr"},
    ])
    set_shape_paragraphs(shapes["Text 10"], [
        {"text": "¹Tekirdağ Namık Kemal Üniversitesi, Çorlu Mühendislik Fakültesi, Bilgisayar Mühendisliği", "sz": 880, "color": "E2E8F0", "align": "ctr"},
        {"text": "Danışman Öğretim Üyesi: Prof. Dr. Erdinç UZUN", "bold": True, "sz": 980, "color": "FFFFFF", "align": "ctr"},
    ])

    # OZET (x=0.44in y=2.70in w=5.18in h=2.15in — icerigi kutu icine tam sigdir)
    xfrm14 = shapes["Text 14"].find(".//a:ext", NS)
    if xfrm14 is not None:
        xfrm14.attrib["cy"] = str(int(round(2.15 * 914400)))
    set_shape_paragraphs(shapes["Text 14"], [
        {"text": "Bu çalışma, TEKNOFEST Savaşan İHA konseptinde sabit kanatlı bir avcı İHA'nın gökyüzündeki tekli ve çoklu rakip İHA'ları gerçek zamanlı algılayıp **4.0 s kesintisiz Vuruş Alanı** içinde takip etmesini sağlamaktadır.", "sz": 830},
        {"text": "Klasik yalnızca-görüntü (IBVS/PID) güdümünde uzak hedef kaybı ve CPU çıkarım bloklaması (2.2 FPS) yaşandığından; sistem **Asenkron YOLOv8n (imgsz=960)**, **3B Sabit Hızlı Kalman Filtresi**, **Orantılı Seyrüsefer (PN)** ve 6 İHA arasından en uygun hedefi seçen **CokluHedefSecici** mimarisiyle yenilenmiştir.", "sz": 830},
        {"text": "Gazebo + ArduPlane 6-DOF SITL testlerinde domain-uyarlı model **mAP@50'yi %2.05'ten %76.36'ya**, ana kontrol döngüsü hızını **730 FPS'ye (1.4 ms)** çıkarmış; uzun koşuda **109 adet 4s kilit (%88.79 Recall)** elde edilmiştir.", "sz": 830},
    ])

    # GIRIS VE MOTIVASYON
    set_shape_paragraphs(shapes["Text 18"], [
        {"text": "• **Problem:** Sabit kanatlı İHA'lar havada duramadığından keskin dönüş ve hız farklarında küçük hava hedefleri kameradan kolayca çıkmaktadır.", "sz": 820},
        {"text": "• **Kısıtlar:** Gerçek İHA verisiyle eğitilen YOLO modelleri simülasyonda başarısız kalmakta (%2.05 mAP@50); senkron CPU çıkarımı (~250–458 ms) döngüyü kilitlemektedir.", "sz": 820},
        {"text": "• **Katkımız:** Sentetik Gazebo domain uyarlaması, **>500 FPS asenkron algılama**, 3B Kalman+PN güdümü, rüzgar/çift gerçek uçak doğrulaması ve 6 İHA'lı filo seçimi + 2B Taktik Radar geliştirilmiştir.", "sz": 820},
    ])

    # ILGILI CALISMALAR
    set_shape_paragraphs(shapes["Text 22"], [
        {"text": "• **Chaumette & Hutchinson (2006):** Klasik IBVS image Jacobian ve görünür alan kısıtları — kanatlı İHA kısıtlarında hibrit konuma ihtiyaç duyulur.", "sz": 780},
        {"text": "• **Welch & Bishop (1995) / Kalman:** Gürültülü ve seyrek (`1 Hz`) konum ölçümlerinde 6-durumlu sabit hızlı durum kestirimi.", "sz": 780},
        {"text": "• **Park vd. (2004) & Beard & McLain (2012):** Sabit kanatlı İHA yörünge takibi (L1/PN) ve ArduPilot TECS hız-irtifa kontrolü.", "sz": 780},
        {"text": "**Boşluk:** Havadan havaya küçük hedef + `1 Hz` telemetri + çoklu hedef seçimini 6-DOF SITL'de birleştiren uçtan uca ablasyon eksikliği giderilmiştir.", "sz": 780},
    ])

    # VERI KUMESI
    set_shape_paragraphs(shapes["Text 26"], [
        {"text": "• **Veri Kaynağı:** **siha_dataset** (4.524 gerçek İHA karesi, tek sınıf) + Gazebo GT izüşümüyle toplanan **gazebo_veriseti** (326 kare: hipodrom + kaçış).", "sz": 810},
        {"text": "• **Sızıntısız Bölme:** `siha_dataset` %80.1 Eğitim / %15.0 Doğrulama / %5.0 Test; Gazebo `hipodrom` eğitimde, `kacis` doğrulamada tutuldu.", "sz": 810},
        {"text": "• **Eşik ve Ön İşleme:** RTX 4060'ta `imgsz=960` karma eğitim (80 epoch); PR taramasıyla `--conf = 0.14` (FP/kare=0.244) seçilmiştir.", "sz": 810},
    ])

    # VERI DAGILIMI GORSELI (Text 31 kaldirilip fig_veri_dagilimi.png konulacak)
    set_shape_paragraphs(shapes["Text 31"], [""])

    # DENEYSEL KURULUM
    set_shape_paragraphs(shapes["Text 35"], [
        {"text": "• **Simülasyon & Otopilot:** Gazebo Harmonic 6-DOF + **ArduPlane V4.7 SITL** (`mini_talon_vtail`, 63° HFOV, `ARSPD_TYPE=0` pitotsuz TECS, `12–22 m/s`).", "sz": 800},
        {"text": "• **Test Donanımı:** Eğitim **RTX 4060 GPU**; canlı uçuş/çıkarım **Intel Core i7-13650HX CPU (8 çekirdek, 7.7 GB RAM, CUDA: False)**.", "sz": 800},
        {"text": "• **Senaryolar:** Hipodrom, Kaçış (`kacis`), Rastgele (`seed=42,101,202`, n=3 tekrar), **~5 m/s Rüzgar**, **Çift Gerçek ArduPlane** (`-I1`) ve **6-İHA Sürüsü**.", "sz": 800},
        {"text": "• **Metrikler:** TEKNOFEST 4.0 s Kilit (%50x%50 Vuruş Alanı, `<=20.9 m`), FOV-İçi Recall, Piksel RMSE (px), Mesafe MAE ve Uçtan Uca Gecikme (ms).", "sz": 800},
    ])

    # ONERILEN YONTEM (ust yari kisa adimlar, alt yari fig_yontem_akis.png)
    set_shape_paragraphs(shapes["Text 39"], [
        {"text": "• **Asenkron Algılama:** YOLOv8n çıkarımı ayrı iş parçacığında (`242 ms`) koşar; ana güdüm döngüsü **`1.4–1.6 ms` (>620 FPS)** çalışır.", "sz": 810},
        {"text": "• **Çoklu Hedef Seçici & Kalman:** `1 Hz` konumları Mesafe (`40–160 m`), Burun/Kuyruk açısı ve histerezis ile puanlar; **6-durumlu Kalman** ara konumları doldurur.", "sz": 810},
        {"text": "• **PN Güdümü & Gökyüzü Ofseti:** `irtifa_ofset_m = -1.2 m` ile hedef parlak gökyüzünde tutulur; `<= 34 m` mesafe kilidiyle `HIZ_ESIT` (~14 m/s) uygulanır.", "sz": 810},
    ])

    # DENEYSEL SONUCLAR TABLOSU (Table 0)
    tbl = slide_root.find(".//p:graphicFrame//a:tbl", NS)
    if tbl is not None:
        trs = tbl.findall("a:tr", NS)
        table_data = [
            ("Yöntem / Senaryo", "4s Kilit (YOLO / GT)", "FOV Recall", "Döngü / MAE"),
            ("Saf PID Baz (v1, tutma=0)", "3 / 0 (%22.8 / %0)", "%55.94", "1.4ms / 106.8m"),
            ("Kalman Kapalı (--no-kalman)", "1 / 0 (%29.5 / %10.4)", "%62.22", "1.6ms / 18.47m"),
            ("Önerilen v2 + Uzun Demo", "109 / 101 (%44.2 / %39.6)", "%88.79", "1.4ms / 6.59m"),
        ]
        for r_idx, row_vals in enumerate(table_data):
            if r_idx < len(trs):
                tcs = trs[r_idx].findall("a:tc", NS)
                for c_idx, val in enumerate(row_vals):
                    if c_idx < len(tcs):
                        update_table_cell(tcs[c_idx], val, sz=770 if r_idx > 0 else 820, bold=(r_idx == 0 or r_idx == 3))

    # Deneysel Sonuclar alt kismi icin ek kucuk bulgu kutusu (y=7.34in .. 8.48in)
    add_textbox_xml(
        spTree, max_id + 1, "AblasyonOzet",
        x_in=6.08, y_in=7.36, w_in=5.18, h_in=1.10,
        lines_spec=[
            {"text": "**Çoklu Tekrar (n=3, Ort ± Std) & Ek Doğrulamalar:**", "bold": True, "sz": 800, "color": "0D3B66"},
            {"text": "• **Hipodrom:** %37.0±8.7 YOLO (%32.2±6.5 GT), **Kaçış:** %60.1±21.2 Recall, **Rastgele:** %14.3±10.2.", "sz": 780},
            {"text": "• **KOMUT_TUTMA (0.85 s):** Gereksiz `ARAMA` kaybı `337→157` (**-%53.4**); Det RMSE `240.9→145.6 px` (**-%39.6**).", "sz": 780},
            {"text": "• **Zorlu Koşullar:** 4.95 m/s rüzgar (%48.1 Recall); Çift ArduPlane `20.2 m` kuyruk; **6-İHA Sürüsü v2** `290.8 px` (4 hedef).", "sz": 780},
        ],
    )
    max_id += 1

    # GRAFIKLER / GORSELLER placeholder temizle
    set_shape_paragraphs(shapes["Text 52"], [""])

    # TARTISMA
    set_shape_paragraphs(shapes["Text 56"], [
        {"text": "• **Domain Uyumu:** Yalnızca gerçek veride (%2.05 mAP@50) kalan model, az miktarda GT sentetik veri + `imgsz=960` ile %76.36'ya sıçramıştır.", "sz": 810},
        {"text": "• **Kalman & Tutma Katkısı:** Kalman kapatıldığında GT 4s kilit `15–19'dan 0'a` çökmüş; `0.85 s` tamponu ise kısa kopmalarda mod geçişini yarıya indirmiştir.", "sz": 810},
        {"text": "• **Kısıtlar:** `4.95 m/s` yan rüzgarda yengeç açısı kaynaklı yatay kayma (`X RMSE: 342 px`) ve 6-İHA sürüsünde geniş açılı hedeflere sert dönüş gözlenmiştir.", "sz": 810},
    ])

    # SONUC VE GELECEK CALISMA
    set_shape_paragraphs(shapes["Text 60"], [
        {"text": "• **Sonuç 1 (Algılama & Hız):** Asenkron YOLOv8n (`imgsz=960`) ve gökyüzü arka planı ofseti (`-1.2 m`) ile **%88.79 FOV Recall**, **1.4 ms döngü (730 FPS)** ve **109 adet 4s kilit** başarılmıştır.", "sz": 810},
        {"text": "• **Sonuç 2 (İstatistik & Ölçeklenebilirlik):** 3 senaryo tekrarları, çift gerçek 6-DOF ArduPlane takibi (`20.2 m`) ve 6 uçaklı sürü seçimi + 2B Taktik Radar ile doğrulanmıştır.", "sz": 810},
        {"text": "", "sz": 400},
        {"text": "**Gelecek Çalışmalar:**", "bold": True, "sz": 840, "color": "0D3B66"},
        {"text": "• ÇMF-AI-LAB sunucusunda aynı veri kümesiyle **YOLOv8n / s / m** ve `640 vs 960` karşılaştırmalı eğitim.", "sz": 810},
        {"text": "• Gömülü uçuş bilgisayarı (**Jetson / RPi**) üzerinde ONNX/TensorRT çıkarım gecikme ve güç ölçümü.", "sz": 810},
        {"text": "• Yan rüzgar için L1 integral telafisi ve çoklu-hedef geçişlerinde ön-konu (`< 65°`) yumuşatması.", "sz": 810},
    ])

    # Footer
    set_shape_paragraphs(shapes["Text 63"], [
        {"text": "📧 github.com/Alpagut-2027/siha-merkez-yazilim   |   📍 NKÜ Çorlu Mühendislik Fakültesi, Tekirdağ", "sz": 760, "color": "FFFFFF"},
    ])
    set_shape_paragraphs(shapes["Text 64"], [
        {"text": "Alpagut Savaşan İHA Bitirme Projesi  ·  Danışman: Prof. Dr. Erdinç UZUN  ·  Aralık 2026", "sz": 760, "color": "E2E8F0", "align": "r"},
    ])

    # Gorselleri ppt/media altina ve iliskilere ekle
    medya_ekle = [
        ("qr_github.png", qr_path, "QRCodeGitHub", 9.96, 0.20, 1.40, 1.54),
        ("fig_veri_dagilimi.png", veri_fig, "VeriDagilimiFig", 0.36, 10.22, 5.34, 2.74),
        ("fig_yontem_akis.png", yontem_fig, "YontemAkisFig", 6.04, 3.88, 5.26, 1.38),
        ("fig_deney_sonuc.png", deney_fig, "DeneySonucFig", 6.02, 9.06, 5.30, 1.63),
    ]
    existing_rids = [int(r.attrib["Id"].replace("rId", "")) for r in rels_root]
    next_rid = max(existing_rids) + 1

    for fname, path_obj, obj_name, x_in, y_in, w_in, h_in in medya_ekle:
        rid = f"rId{next_rid}"
        next_rid += 1
        max_id += 1
        files[f"ppt/media/{fname}"] = path_obj.read_bytes()
        etree.SubElement(
            rels_root,
            "Relationship",
            Id=rid,
            Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/image",
            Target=f"../media/{fname}",
        )
        add_picture_xml(spTree, max_id, obj_name, rid, x_in, y_in, w_in, h_in)

    files["ppt/slides/slide1.xml"] = etree.tostring(slide_root, xml_declaration=True, encoding="UTF-8", standalone="yes")
    files["ppt/slides/_rels/slide1.xml.rels"] = etree.tostring(rels_root, xml_declaration=True, encoding="UTF-8", standalone="yes")

    with zipfile.ZipFile(CIKTI_PPTX, "w", zipfile.ZIP_DEFLATED) as zout:
        for name, data in files.items():
            zout.writestr(name, data)
    print(f"[BASARILI] PPTX olusturuldu -> {CIKTI_PPTX}")


def build_a3_pdf_mirror(qr_path: Path, veri_fig: Path, yontem_fig: Path, deney_fig: Path):
    """Onizleme ve temiz PDF cikti icin ayni yerlesimde A3 Dikey PDF uretir."""
    fdir = "/usr/share/fonts/truetype/dejavu/"
    pdfmetrics.registerFont(TTFont("DS", os.path.join(fdir, "DejaVuSans.ttf")))
    pdfmetrics.registerFont(TTFont("DSB", os.path.join(fdir, "DejaVuSans-Bold.ttf")))

    W, H = A3  # 11.69in x 16.54in = 841.89 x 1190.55 pt
    c = rl_canvas.Canvas(str(CIKTI_PDF), pagesize=A3)

    def y_top(top_in, h_in=0.0):
        return H - (top_in + h_in) * inch

    # Arka plan acik gri
    c.setFillColor(colors.HexColor("#F1F5F9"))
    c.rect(0, 0, W, H, stroke=0, fill=1)

    # Header lacivert serit
    c.setFillColor(colors.HexColor("#0D3B66"))
    c.rect(0, y_top(0, 2.10), W, 2.10 * inch, stroke=0, fill=1)
    c.setFillColor(colors.HexColor("#F59E0B"))
    c.rect(0, y_top(2.03, 0.07), W, 0.07 * inch, stroke=0, fill=1)

    # Orijinal NKU logosunu PPTX icinden cekip sol uste koy
    with zipfile.ZipFile(SABLON_PPTX) as z:
        logo_bytes = z.read("ppt/media/image1.png")
    logo_tmp = GORSEL_DIZIN / "_nku_logo.png"
    logo_tmp.write_bytes(logo_bytes)
    c.drawImage(str(logo_tmp), 0.30 * inch, y_top(0.18, 1.60), width=1.55 * inch, height=1.60 * inch, mask="auto")
    c.drawImage(str(qr_path), 9.95 * inch, y_top(0.18, 1.56), width=1.42 * inch, height=1.56 * inch)

    # Baslik ve yazarlar (logo 1.9in ve QR 9.9in arasinda tam ortali ve tasmaz)
    c.setFillColor(colors.white)
    c.setFont("DSB", 13.0)
    c.drawCentredString(W / 2, H - 0.33 * inch, "T.C. TEKİRDAĞ NAMIK KEMAL ÜNİVERSİTESİ")
    c.setFont("DS", 10.0)
    c.setFillColor(colors.HexColor("#E2E8F0"))
    c.drawCentredString(W / 2, H - 0.54 * inch, "Çorlu Mühendislik Fakültesi – Bilgisayar Mühendisliği Bölümü")
    c.setFont("DSB", 13.8)
    c.setFillColor(colors.white)
    c.drawCentredString(W / 2, H - 0.88 * inch, "ALPAGUT: Sabit Kanatlı İHA için Derin Öğrenme ve 3B Kalman")
    c.drawCentredString(W / 2, H - 1.12 * inch, "Destekli Otonom Çoklu Hava Hedefi Takip ve Kilitlenme Sistemi")
    c.setFont("DSB", 9.8)
    c.drawCentredString(W / 2, H - 1.43 * inch, "Yiğit AVSEREN (2230656011)   ·   Tunahan MUTLU (2230656613)")
    c.setFont("DS", 8.5)
    c.setFillColor(colors.HexColor("#CBD5E1"))
    c.drawCentredString(W / 2, H - 1.65 * inch, "Tekirdağ Namık Kemal Üniversitesi, Çorlu Mühendislik Fakültesi")
    c.setFont("DSB", 9.2)
    c.setFillColor(colors.white)
    c.drawCentredString(W / 2, H - 1.86 * inch, "Danışman Öğretim Üyesi: Prof. Dr. Erdinç UZUN")

    def draw_card(x_in, top_in, w_in, h_in, title, body_paras=None, image_path=None, img_top_in=None, img_h_in=None, font_sz=7.8, leading=10.3):
        # Beyaz kart + ince cerceve
        c.setFillColor(colors.white)
        c.setStrokeColor(colors.HexColor("#CBD5E1"))
        c.setLineWidth(0.8)
        c.roundRect(x_in * inch, y_top(top_in, h_in), w_in * inch, h_in * inch, 4, stroke=1, fill=1)
        # Baslik bar
        c.setFillColor(colors.HexColor("#0D3B66"))
        c.roundRect(x_in * inch, y_top(top_in, 0.32), w_in * inch, 0.32 * inch, 3, stroke=0, fill=1)
        c.setFillColor(colors.white)
        c.setFont("DSB", 10.2)
        c.drawString((x_in + 0.14) * inch, y_top(top_in, 0.22), title)

        cur_top = top_in + 0.37
        if body_paras:
            st = ParagraphStyle("P", fontName="DS", fontSize=font_sz, leading=leading, textColor=colors.HexColor("#1E293B"), spaceAfter=2.5)
            for txt in body_paras:
                html_txt = txt.replace("`", "")
                while "**" in html_txt:
                    html_txt = html_txt.replace("**", "<b>", 1).replace("**", "</b>", 1)
                p = Paragraph(html_txt, st)
                pw, ph = p.wrap((w_in - 0.26) * inch, h_in * inch)
                p.drawOn(c, (x_in + 0.13) * inch, y_top(cur_top, ph / inch))
                cur_top += ph / inch + 0.03
        if image_path is not None:
            it = img_top_in if img_top_in is not None else cur_top
            ih = img_h_in if img_h_in is not None else (top_in + h_in - it - 0.08)
            c.drawImage(str(image_path), (x_in + 0.08) * inch, y_top(it, ih), width=(w_in - 0.16) * inch, height=ih * inch, preserveAspectRatio=True, anchor="c")

    # Sol Sutun (yukseklik ve punto oranlari tam dolu ve dengeli olacak sekilde ayarlandi)
    draw_card(0.30, 2.28, 5.46, 2.24, "ÖZET", [
        "Bu çalışma, TEKNOFEST Savaşan İHA görevinde sabit kanatlı bir avcı İHA'nın (Mini Talon V-Tail) tekli ve çoklu rakip İHA'ları gerçek zamanlı algılayıp **4.0 s kesintisiz Vuruş Alanı** içinde takip etmesini sağlamaktadır.",
        "Yalnızca-görüntü (IBVS/PID) güdümünde uzak hedef kaybı ve CPU çıkarım bloklaması (2.2 FPS) yaşandığından; sistem **Asenkron YOLOv8n (imgsz=960)**, **3B Sabit Hızlı Kalman Filtresi**, **Orantılı Seyrüsefer (PN)** ve 6 İHA arasından en uygun hedefi seçen **CokluHedefSecici** mimarisiyle yenilenmiştir.",
        "Gazebo + ArduPlane 6-DOF SITL testlerinde domain-uyarlı model **mAP@50'yi %2.05'ten %76.36'ya**, ana döngü hızını **730 FPS'ye (1.4 ms)** çıkarmış; uzun uçuşta **109 adet 4 s kilit (%88.79 Recall, 6.59 m MAE)** başarılmıştır.",
    ], font_sz=8.4, leading=11.4)
    draw_card(0.30, 4.63, 5.46, 1.66, "GİRİŞ VE MOTİVASYON", [
        "• **Problem:** Sabit kanatlı İHA'lar havada asılı kalamadığından keskin dönüş ve hız farklarında küçük hava hedefleri kameradan hızla çıkmaktadır.",
        "• **Mevcut Kısıtlar:** Gerçek verilerle eğitilen modeller simülasyonda başarısız kalmakta (%2.05 mAP@50); senkron çıkarım (~250–458 ms) döngüyü kilitlemektedir.",
        "• **Katkımız:** Sentetik domain uyarlaması, **>500 FPS asenkron algılama**, 3B Kalman+PN, rüzgar/çift uçak doğrulaması ve 6-İHA filo seçimi + 2B Taktik Radar sunulmuştur.",
    ], font_sz=8.2, leading=11.0)
    draw_card(0.30, 6.40, 5.46, 1.72, "İLGİLİ ÇALIŞMALAR", [
        "• **Chaumette & Hutchinson (2006):** IBVS Jacobian kısıtları — sabit kanatta hibrit 3B güdüm gerektirir.",
        "• **Welch & Bishop (1995):** Gürültülü 1 Hz konumlarda 6-durumlu doğrusal Kalman durum kestirimi.",
        "• **Park vd. (2004) & Beard & McLain (2012):** Kanatlı İHA L1/PN güdümü ve ArduPilot TECS kontrolü.",
        "• **Rozantsev vd. (2017) & Zheng vd. (2021):** Havadan havaya küçük İHA görsel tespiti (radar yük kısıtı).",
        "**Araştırma Boşluğu:** Küçük hedef + 1 Hz telemetri + çoklu hedef seçimi 6-DOF ablasyonlarıyla kapatılmıştır.",
    ], font_sz=7.45, leading=9.8)
    draw_card(0.30, 8.23, 5.46, 1.38, "VERİ KÜMESİ", [
        "• **Kaynaklar:** **siha_dataset** (4.524 gerçek İHA karesi, tek sınıf) + Gazebo GT izüşümlü **gazebo_veriseti** (326 kare).",
        "• **Sızıntısız Bölme:** siha_dataset %80.1 Eğitim / %15.0 Doğrulama / %5.0 Test; Gazebo kaçış manevraları doğrulamada tutuldu.",
        "• **Ön İşleme & Eşik:** RTX 4060'ta imgsz=960 karma eğitim (80 ep.); PR taramasıyla conf = 0.14 (FP/kare=0.244) seçildi.",
    ], font_sz=8.2, leading=11.0)
    draw_card(0.30, 9.72, 5.46, 3.52, "VERİ DAĞILIMI / ÖRNEK GÖRSELLER", image_path=veri_fig, img_top_in=10.12, img_h_in=3.02)
    draw_card(0.30, 13.35, 5.46, 2.51, "DENEYSEL KURULUM", [
        "• **Simülasyon & Otopilot:** Gazebo Harmonic 6-DOF + **ArduPlane V4.7 SITL** (mini_talon_vtail, 63° HFOV, pitotsuz ARSPD_TYPE=0 TECS, 12–22 m/s).",
        "• **Test Donanımı:** Karma eğitim **RTX 4060 GPU**; canlı çıkarım ve uçuşlar **Intel i7-13650HX CPU (8 çekirdek, 7.7 GB RAM, CUDA: False)** üzerinde koşuldu.",
        "• **Senaryolar:** Hipodrom, Kaçış, Rastgele (seed=42,101,202, n=3 tekrar), **4.95 m/s Rüzgar**, **Çift ArduPlane** (-I1) ve **6-İHA Sürüsü**.",
        "• **Değerlendirme:** TEKNOFEST 4.0 s Kilit (%50x%50 Vuruş Alanı, <=20.9 m), FOV-İçi Recall, Piksel RMSE (Det/GT), Mesafe MAE ve gecikme kırılımı.",
        "• **Ablasyon Parametreleri:** Kalman (Açık/Kapalı), KOMUT_TUTMA (0.0 vs 0.85 s), Görüntü Derotasyonu ve Hibrit vs Konum Güdümü.",
    ], font_sz=8.1, leading=11.0)

    # Sag Sutun
    draw_card(5.94, 2.28, 5.46, 3.22, "ÖNERİLEN YÖNTEM", [
        "• **Asenkron Algılama:** YOLOv8n (imgsz=960) ayrı thread'de (242 ms) çalışır; ana kontrol döngüsü **1.4–1.6 ms (>620 FPS)** akar.",
        "• **Çoklu Hedef Seçici & Kalman:** 1 Hz adayları Mesafe (40–160 m), Burun/Kuyruk açısı ve histerezisle puanlar; **Kalman** ara konumları kestirir.",
        "• **PN Güdümü & Gökyüzü Ofseti:** irtifa_ofset_m = -1.2 m ile hedef parlak gökyüzünde tutulur; <= 34 m fren kilidiyle HIZ_ESIT (~14 m/s) uygulanır.",
    ], image_path=yontem_fig, img_top_in=3.86, img_h_in=1.54, font_sz=8.2, leading=11.0)

    draw_card(5.94, 5.62, 5.46, 3.12, "DENEYSEL SONUÇLAR")
    # 5 satirli tablo cizimi
    th = ParagraphStyle("TH", fontName="DSB", fontSize=7.3, leading=9.2, textColor=colors.white, alignment=1)
    tc = ParagraphStyle("TC", fontName="DS", fontSize=7.1, leading=8.9, textColor=colors.HexColor("#1E293B"), alignment=1)
    tcb = ParagraphStyle("TCB", fontName="DSB", fontSize=7.1, leading=8.9, textColor=colors.HexColor("#0D3B66"), alignment=1)
    tdata = [
        [Paragraph("Yöntem / Senaryo", th), Paragraph("4s Kilit (YOLO / GT)", th), Paragraph("Recall", th), Paragraph("Döngü / MAE", th)],
        [Paragraph("Saf PID Baz (v1, tutma=0)", tc), Paragraph("3 / 0 (%22.8 / %0)", tc), Paragraph("%55.94", tc), Paragraph("1.4ms / 106.8m", tc)],
        [Paragraph("Kalman Kapalı (--no-kalman)", tc), Paragraph("1 / 0 (%29.5 / %10.4)", tc), Paragraph("%62.22", tc), Paragraph("1.6ms / 18.47m", tc)],
        [Paragraph("6-İHA Sürüsü v2 (4 Hedef)", tc), Paragraph("12 / 7 (%19.5 / %11.7)", tc), Paragraph("%68.99", tc), Paragraph("1.6ms / 28.23m", tc)],
        [Paragraph("Önerilen v2 + Uzun Demo", tcb), Paragraph("109 / 101 (%44.2 / %39.6)", tcb), Paragraph("%88.79", tcb), Paragraph("1.4ms / 6.59m", tcb)],
    ]
    tbl = Table(tdata, colWidths=[1.88 * inch, 1.38 * inch, 0.72 * inch, 1.20 * inch])
    tbl.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#0D3B66")),
        ("BACKGROUND", (0, 4), (-1, 4), colors.HexColor("#E8F4F8")),
        ("INNERGRID", (0, 0), (-1, -1), 0.4, colors.HexColor("#CBD5E1")),
        ("BOX", (0, 0), (-1, -1), 0.8, colors.HexColor("#0D3B66")),
        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
        ("TOPPADDING", (0, 0), (-1, -1), 2.5),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 2.5),
    ]))
    tw, th_val = tbl.wrapOn(c, 5.20 * inch, 1.50 * inch)
    tbl.drawOn(c, 6.08 * inch, y_top(6.02, th_val / inch))

    # Ablasyon ozel ozet
    cur_y = 6.04 + th_val / inch + 0.08
    st_abl = ParagraphStyle("ABL", fontName="DS", fontSize=7.6, leading=10.2, textColor=colors.HexColor("#1E293B"), spaceAfter=2.2)
    for line in [
        "<b>Çoklu Tekrar (n=3, Ort ± Std) &amp; Zorlu Doğrulamalar:</b>",
        "• <b>Hipodrom:</b> %37.0±8.7 YOLO (%32.2±6.5 GT) | <b>Kaçış:</b> %60.1±21.2 Recall | <b>Rastgele:</b> %14.3±10.2",
        "• <b>KOMUT_TUTMA (0.85 s):</b> Gereksiz ARAMA düşüşü 337→157 (-%53.4); Det RMSE 240.9→145.6 px (-%39.6).",
        "• <b>Rüzgar &amp; Çift Uçak:</b> 4.95 m/s rüzgarda %48.1 Recall; Çift ArduPlane'de 20.2 m kuyruk takibi (%66.6 Recall).",
    ]:
        p = Paragraph(line, st_abl)
        _, ph = p.wrap(5.18 * inch, 1.2 * inch)
        p.drawOn(c, 6.08 * inch, y_top(cur_y, ph / inch))
        cur_y += ph / inch + 0.02

    draw_card(5.94, 8.86, 5.46, 2.18, "GRAFİKLER || GÖRSELLER", image_path=deney_fig, img_top_in=9.22, img_h_in=1.74)
    draw_card(5.94, 11.16, 5.46, 1.82, "TARTIŞMA", [
        "• **Domain Uyumu:** Yalnızca gerçek veride (%2.05 mAP@50) kalan model, 326 Gazebo karesi + imgsz=960 karma eğitimiyle %76.36'ya sıçramıştır.",
        "• **Kalman & Tutma Katkısı:** Kalman kapalıyken GT 4s kilit 15–19'dan 0'a çökmüş; 0.85 s tamponu ise kısa kopmalarda mod geçişini yarıya kesmiştir.",
        "• **Çoklu Hedef İyileştirmesi:** Yanlış kutu eşleme engeli ve < 35 m sollama cezası sonrası 6-İHA sürüsünde RMSE 390.7→290.8 px (-%25.6) iyileşmiştir.",
        "• **Kısıtlar:** 4.95 m/s yan rüzgarda yengeç açısı kaynaklı yatay kayma (342 px) ve 6-İHA geçişlerinde geniş açılı hedeflere sert dönüş gözlenmiştir.",
    ], font_sz=8.1, leading=11.0)
    draw_card(5.94, 13.10, 5.46, 2.76, "SONUÇ VE GELECEK ÇALIŞMA", [
        "• **Sonuç 1 (Algılama & Hız):** Asenkron YOLOv8n (imgsz=960) ve -1.2 m gökyüzü ofsetiyle **%88.79 Recall**, **1.4 ms döngü (730 FPS)** ve **109 adet 4s kilit** başarılmıştır.",
        "• **Sonuç 2 (İstatistik & Ölçeklenebilirlik):** 3 senaryo tekrarları, çift gerçek 6-DOF ArduPlane takibi (20.2 m) ve 6 uçaklı sürü seçimi + 2B Taktik Radar doğrulanmıştır.",
        "• **Gelecek Çalışma — ÇMF-AI-LAB:** Aynı karma veri kümesinde **YOLOv8n / s / m** ve 640 vs 960 çözünürlük kıyası yapılacaktır.",
        "• **Gelecek Çalışma — Gömülü Optimizasyon:** **Jetson / Raspberry Pi** üzerinde ONNX/TensorRT gerçek zamanlı çıkarım gecikmesi ve güç ölçümü alınacaktır.",
        "• **Gelecek Çalışma — Dayanıklı Kontrol:** Yan rüzgar için L1 integral telafisi ve çoklu-hedef geçişlerinde ön-konu (< 65°) yumuşatması eklenecektir.",
    ], font_sz=8.2, leading=11.3)

    # Footer
    c.setFillColor(colors.HexColor("#0D3B66"))
    c.rect(0, 0, W, 0.58 * inch, stroke=0, fill=1)
    c.setFillColor(colors.HexColor("#F59E0B"))
    c.rect(0, 0.52 * inch, W, 0.06 * inch, stroke=0, fill=1)
    c.setFillColor(colors.white)
    c.setFont("DS", 7.8)
    c.drawString(0.30 * inch, 0.22 * inch, "github.com/Alpagut-2027/siha-merkez-yazilim   |   NKÜ Çorlu Mühendislik Fakültesi, Tekirdağ")
    c.drawRightString(W - 0.30 * inch, 0.22 * inch, "Alpagut Savaşan İHA Bitirme Projesi  ·  Danışman: Prof. Dr. Erdinç UZUN  ·  Aralık 2026")

    c.showPage()
    c.save()
    print(f"[BASARILI] A3 PDF olusturuldu -> {CIKTI_PDF}")


def main():
    GORSEL_DIZIN.mkdir(parents=True, exist_ok=True)
    qr_path = GORSEL_DIZIN / "qr_github.png"
    veri_fig = GORSEL_DIZIN / "fig_veri_dagilimi.png"
    yontem_fig = GORSEL_DIZIN / "fig_yontem_akis.png"
    deney_fig = GORSEL_DIZIN / "fig_deney_sonuc.png"

    generate_qr_png(GITHUB_URL, qr_path)
    generate_veri_dagilimi_fig(veri_fig)
    generate_yontem_akis_fig(yontem_fig)
    generate_deney_sonuc_fig(deney_fig)

    build_pptx(qr_path, veri_fig, yontem_fig, deney_fig)
    build_a3_pdf_mirror(qr_path, veri_fig, yontem_fig, deney_fig)


if __name__ == "__main__":
    main()
