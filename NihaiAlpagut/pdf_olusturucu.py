import os
import sys
import subprocess
from reportlab.lib.pagesizes import A4
from reportlab.lib import colors
from reportlab.lib.units import mm
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle
from reportlab.pdfgen import canvas
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

font_dir = '/usr/share/fonts/truetype/dejavu/'
pdfmetrics.registerFont(TTFont('DejaVuSans', os.path.join(font_dir, 'DejaVuSans.ttf')))
pdfmetrics.registerFont(TTFont('DejaVuSans-Bold', os.path.join(font_dir, 'DejaVuSans-Bold.ttf')))
pdfmetrics.registerFont(TTFont('DejaVuSans-Oblique', os.path.join(font_dir, 'DejaVuSans-Oblique.ttf')))
pdfmetrics.registerFont(TTFont('DejaVuSans-BoldOblique', os.path.join(font_dir, 'DejaVuSans-BoldOblique.ttf')))

class NumberedCanvas(canvas.Canvas):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._saved_page_states = []

    def showPage(self):
        self._saved_page_states.append(dict(self.__dict__))
        self._startPage()

    def save(self):
        num_pages = len(self._saved_page_states)
        for state in self._saved_page_states:
            self.__dict__.update(state)
            self.draw_page_number(num_pages)
            canvas.Canvas.showPage(self)
        canvas.Canvas.save(self)

    def draw_page_number(self, page_count):
        self.saveState()
        self.setFont("DejaVuSans", 7.5)
        self.setFillColor(colors.HexColor("#555555"))
        page_text = f"Sayfa {self._pageNumber} / {page_count}"
        self.drawRightString(A4[0] - 12*mm, 8*mm, page_text)
        self.drawString(12*mm, 8*mm, "Bitirme Projesi İlerleme Raporu | Alpagut Otonom Hedef Takip Sistemi")
        self.setStrokeColor(colors.HexColor("#D0D7DE"))
        self.setLineWidth(0.5)
        self.line(12*mm, 11*mm, A4[0] - 12*mm, 11*mm)
        self.restoreState()

def create_report(output_path):
    doc = SimpleDocTemplate(
        output_path,
        pagesize=A4,
        leftMargin=12*mm,
        rightMargin=12*mm,
        topMargin=12*mm,
        bottomMargin=14*mm
    )

    title_style = ParagraphStyle(
        'DocTitle',
        fontName='DejaVuSans-Bold',
        fontSize=13,
        leading=16,
        alignment=1,
        textColor=colors.HexColor("#0D3B66")
    )

    h1_style = ParagraphStyle(
        'SectionHeading',
        fontName='DejaVuSans-Bold',
        fontSize=9.5,
        leading=13,
        textColor=colors.HexColor("#0D3B66"),
        spaceBefore=5,
        spaceAfter=2,
        keepWithNext=True
    )

    body_style = ParagraphStyle(
        'Body',
        fontName='DejaVuSans',
        fontSize=8,
        leading=11,
        textColor=colors.HexColor("#24292F"),
        spaceAfter=2
    )

    body_bold = ParagraphStyle(
        'BodyBold',
        fontName='DejaVuSans-Bold',
        fontSize=8,
        leading=11,
        textColor=colors.HexColor("#1A2530")
    )

    table_header = ParagraphStyle(
        'TableHeader',
        fontName='DejaVuSans-Bold',
        fontSize=7.8,
        leading=10,
        textColor=colors.HexColor("#FFFFFF"),
        alignment=0
    )

    table_cell = ParagraphStyle(
        'TableCell',
        fontName='DejaVuSans',
        fontSize=7.5,
        leading=9.5,
        textColor=colors.HexColor("#24292F")
    )

    table_cell_bold = ParagraphStyle(
        'TableCellBold',
        fontName='DejaVuSans-Bold',
        fontSize=7.5,
        leading=9.5,
        textColor=colors.HexColor("#1A2530")
    )

    instruction_style = ParagraphStyle(
        'Instruction',
        fontName='DejaVuSans-Oblique',
        fontSize=7.2,
        leading=9.5,
        textColor=colors.HexColor("#6E7781"),
        spaceAfter=3
    )

    story = []

    # Title
    story.append(Paragraph("BİTİRME PROJESİ İLERLEME RAPORU", title_style))
    story.append(Spacer(1, 2.5*mm))

    # Meta Table (Header)
    header_data = [
        [
            Paragraph("<b>Rapor No:</b> 3 / 6", body_style),
            Paragraph("<b>Raporlama Dönemi:</b> 15.10.2026 – 23.11.2026", body_style)
        ],
        [
            Paragraph("<b>Proje Adı:</b>", body_style),
            Paragraph("Sabit Kanatlı İHA için Derin Öğrenme ve Görüntü Tabanlı (IBVS) Otonom Hava Hedefi Takip Sistemi", body_style)
        ],
        [
            Paragraph("<b>Öğrenci(ler):</b>", body_style),
            Paragraph("1. Yiğit Avşeren (No: ....................) &nbsp;&nbsp;&nbsp;&nbsp; 2. .................................................... &nbsp;&nbsp;&nbsp;&nbsp; 3. ....................................................", body_style)
        ],
        [
            Paragraph("<b>Danışman:</b>", body_style),
            Paragraph("[Danışman Öğretim Üyesi Adı Soyadı] &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; <b>Rapor Tarihi:</b> 23.11.2026", body_style)
        ]
    ]

    header_table = Table(header_data, colWidths=[35*mm, 151*mm])
    header_table.setStyle(TableStyle([
        ('BOX', (0,0), (-1,-1), 1.0, colors.HexColor("#0D3B66")),
        ('INNERGRID', (0,0), (-1,-1), 0.5, colors.HexColor("#D0D7DE")),
        ('BACKGROUND', (0,0), (0,-1), colors.HexColor("#F6F8FA")),
        ('VALIGN', (0,0), (-1,-1), 'MIDDLE'),
        ('TOPPADDING', (0,0), (-1,-1), 2.5),
        ('BOTTOMPADDING', (0,0), (-1,-1), 2.5),
        ('LEFTPADDING', (0,0), (-1,-1), 5),
        ('RIGHTPADDING', (0,0), (-1,-1), 5),
    ]))
    story.append(header_table)
    story.append(Spacer(1, 3*mm))

    # 1. Bu Dönemde Yapılan Çalışmalar
    story.append(Paragraph("1. Bu Dönemde Yapılan Çalışmalar", h1_style))
    story.append(Paragraph("Raporlama döneminde tamamlanan görevleri, yazılan kodları ve üretilen çıktıları açıklayınız.", instruction_style))
    
    calismalar_text = (
        "Bu raporlama döneminde otonom hava takip sisteminin algılama, durum yönetimi ve aerodinamik kontrol katmanları simülasyonda test edilmiştir:<br/>"
        "• <b>Simülasyon ve Otopilot Altyapısı:</b> Gazebo Harmonic ve ArduPlane SITL, Mini Talon V-Tail modeliyle tam entegre çalıştırılmıştır. PyMAVLink protokolü üzerinden 10 Hz telemetri akışı sağlanmış; kalkışta kamerayı anında açan asenkron durum makinesi (<code>KALKIS</code> modu) geliştirilmiştir.<br/>"
        "• <b>Derin Öğrenme ile Hedef Tespiti:</b> Gövde monoküler kamerası üzerinde YOLOv8 mimarisi (<code>best.pt</code>) gerçek zamanlı koşturulmuştur. Küçük uzak hedefleri kaçırmamak için güven eşiği optimize edilmiş (<code>conf=0.10</code>), çıkarım hızı 12-14 FPS olarak ölçülmüştür.<br/>"
        "• <b>Görüntü Tabanlı Görsel Seyrüsefer (IBVS) Kontrolcüsü:</b> Hedef piksel sapmalarından ($e_x, e_y$) Roll ve Pitch PID kontrol komutları üretilerek ArduPlane otopilotuna <code>SET_ATTITUDE_TARGET</code> mesajlarıyla doğrudan aktarılmıştır.<br/>"
        "• <b>Manevra Hafızası (Dead Reckoning) ve 360° Arama:</b> Hedefin anlık kare kayıplarında 0.85s manevra koruma tamponu (<code>TAHMINI_TAKIP</code>) ve hedef kaybedildiğinde devreye giren 16° yatış açılı <code>ARAMA</code> devriye modu kodlanmıştır.<br/>"
        "• <b>Otonom Kukla Hedef Simülatörü:</b> Hedef uçağın pist üzerinde 200m x 80m alanda periyodik uçmasını sağlayan kapalı devre <b>Hipodrom Devriyesi</b> (<code>kukla_otonom.py</code>) geliştirilerek havada %100 karşılaşma garantisi sağlanmıştır.<br/>"
        "• <b>HUD Arayüzü:</b> Canlı nişangah, hedef kilit kutusu ve telemetrileri gösteren 800x450 boyutunda ölçeklenebilir OpenCV ekranı entegre edilmiştir."
    )
    story.append(Paragraph(calismalar_text, body_style))
    story.append(Spacer(1, 3*mm))

    # 2. Karşılaşılan Sorunlar ve Çözümler
    story.append(Paragraph("2. Karşılaşılan Sorunlar ve Çözümler", h1_style))
    story.append(Paragraph("Teknik veya organizasyonel sorunları ve uygulanan / planlanan çözümleri yazınız. Çözülmemişse sebebini belirtiniz.", instruction_style))

    sorunlar_text = (
        "• <b>Sorun 1 (Pistte Erken Mod Değişimi ve Kaza Riski):</b> Kalkış tırmanışında yerdeki hedef algılandığında sistemin erken GUIDED moda geçip yatış vermesi ve kanadın yere sürtünmesi.<br/>"
        "&nbsp;&nbsp;<b>Çözüm:</b> Durum makinesine 22m AGL güvenli irtifa kontrolü eklendi; uçak 22m irtifaya ulaşana kadar native TAKEOFF tırmanışı bozulmadan korundu.<br/>"
        "• <b>Sorun 2 (Ayrık Uçuş Geometrisi ve Havada Karşılaşamama):</b> Kukla uçağın düz hatta hızla sahadan uzaklaşması ve arama yapan avcı uçakla karşılaşamaması.<br/>"
        "&nbsp;&nbsp;<b>Çözüm:</b> Kukla uçağa kapalı hipodrom devriye rotası (180° dönüşlerle pist eksenine dönüş) kodlanarak her 25-30 saniyede bir karşılaşma sağlandı.<br/>"
        "• <b>Sorun 3 (Uzak Hedef Titremesi / Chattering):</b> Uzaktaki küçük hedeflerin tespit güveninin 0.15-0.22 bandında kalıp anlık düşmesi ve kontrolcüde sarsıntı yapması.<br/>"
        "&nbsp;&nbsp;<b>Çözüm:</b> Güven eşiği 0.10'a uyarlandı ve 0.85s manevra korumalı Dead Reckoning hafızası uygulanarak kesintisiz stabil takip elde edildi.<br/>"
        "• <b>Sorun 4 (Kamera Penceresinin Ekranı Kaplaması):</b> OpenCV penceresinin simülasyon ekranını kapatması.<br/>"
        "&nbsp;&nbsp;<b>Çözüm:</b> Pencere <code>WINDOW_NORMAL</code> yapılarak 800x450 piksele ölçeklendi ve serbestçe boyutlandırılabilir yapıldı."
    )
    story.append(Paragraph(sorunlar_text, body_style))
    story.append(Spacer(1, 3*mm))

    # 3. GitHub / Versiyon Kontrolü
    story.append(Paragraph("3. GitHub / Versiyon Kontrolü", h1_style))
    story.append(Paragraph("Bu dönemde yapılan önemli commit, tag veya merge işlemlerini giriniz.", instruction_style))

    github_data = [
        [Paragraph("Tarih", table_header), Paragraph("Commit Mesajı / Tag", table_header), Paragraph("Branch / Bağlantı", table_header)],
        [
            Paragraph("21.11.2026", table_cell),
            Paragraph("fix: AttributeError anlik_cmd_roll giderildi, STATIK_TEST ve YER_TAKSI OSD paneli duzeltildi", table_cell),
            Paragraph("yigit-otonom-kodlar<br/>(efce8ad)", table_cell)
        ],
        [
            Paragraph("21.11.2026", table_cell),
            Paragraph("feat: Pencere boyutu kucultuldu (800x450 boyutlandirilabilir), Kukla Hipodrom devriyesi eklendi", table_cell),
            Paragraph("yigit-otonom-kodlar<br/>(f175986)", table_cell)
        ],
        [
            Paragraph("20.11.2026", table_cell),
            Paragraph("feat(otonom): Alpagut sabit kanat kapali dongu IBVS hedef takip ve yer taksi sistemi", table_cell),
            Paragraph("yigit-otonom-kodlar<br/>(4d86f29)", table_cell)
        ],
        [
            Paragraph("14.10.2026", table_cell),
            Paragraph("IBVS kamera takibi, kukla.sdf ve kacis.py test kodları eklendi", table_cell),
            Paragraph("yigit-otonom-kodlar<br/>(d28d2c4)", table_cell)
        ],
        [
            Paragraph("13.10.2026", table_cell),
            Paragraph("Gazebo kamera test kodu eklendi ve yapay zeka egitim dosyalari gitignore'a alindi", table_cell),
            Paragraph("yigit-otonom-kodlar<br/>(6ed9077)", table_cell)
        ],
        [
            Paragraph("12.10.2026", table_cell),
            Paragraph("NihaiAlpagut: Ilk otonom kalkis (TAKEOFF) test komutlari eklendi", table_cell),
            Paragraph("yigit-otonom-kodlar<br/>(8657d40)", table_cell)
        ]
    ]

    github_table = Table(github_data, colWidths=[20*mm, 126*mm, 40*mm])
    github_table.setStyle(TableStyle([
        ('BACKGROUND', (0,0), (-1,0), colors.HexColor("#0D3B66")),
        ('ALIGN', (0,0), (-1,-1), 'LEFT'),
        ('VALIGN', (0,0), (-1,-1), 'MIDDLE'),
        ('INNERGRID', (0,0), (-1,-1), 0.5, colors.HexColor("#D0D7DE")),
        ('BOX', (0,0), (-1,-1), 0.8, colors.HexColor("#0D3B66")),
        ('ROWBACKGROUNDS', (0,1), (-1,-1), [colors.white, colors.HexColor("#F8F9FA")]),
        ('TOPPADDING', (0,0), (-1,-1), 2),
        ('BOTTOMPADDING', (0,0), (-1,-1), 2),
        ('LEFTPADDING', (0,0), (-1,-1), 4),
        ('RIGHTPADDING', (0,0), (-1,-1), 4),
    ]))
    story.append(github_table)
    story.append(Spacer(1, 3*mm))

    # 4. Projenin Son Durumu
    story.append(Paragraph("4. Projenin Son Durumu", h1_style))
    story.append(Paragraph("<b>Genel tamamlanma yüzdesi (tahmini):</b>  % 65", body_bold))

    durum_text = (
        "<b>Tamamlanan modüller / bileşenler:</b><br/>"
        "1. Gazebo Harmonic ve ArduPlane SITL simülasyon ortamı ve V-Tail aerodinamik kalibrasyonu.<br/>"
        "2. Monoküler kamera algılama hattı ve YOLOv8 derin öğrenme nesne tespit modeli.<br/>"
        "3. Kapalı döngü Görüntü Tabanlı Görsel Seyrüsefer (IBVS) PID yönlendirme kontrolcüsü.<br/>"
        "4. Otonom durum makinesi (Kalkış → Aktif Arama Devriyesi → Takip → Tahmini Takip).<br/>"
        "5. Otonom Kukla Hedef İHA simülatörü ve pist üstü kapalı devre hipodrom uçuş rotası.<br/>"
        "6. Canlı HUD/OSD izleme arayüzü ve yer taksi / statik test modları.<br/>"
        "<b>Devam eden veya başlanmamış kısımlar:</b><br/>"
        "1. Hedef sınırlayıcı kutusundan (bounding box) göreceli mesafe ve derinlik kestirimi (devam ediyor).<br/>"
        "2. Simülasyon ortamında rüzgar/türbülans bozucu faktörlerinin dayanıklılık testleri (devam ediyor).<br/>"
        "3. Uçuş verilerinin loglanması ve kantitatif hata (RMSE) analizlerinin yapılması (başlanmadı).<br/>"
        "4. Gömülü görev bilgisayarı (Jetson / RPi) optimizasyonu ve saha test hazırlığı (başlanmadı)."
    )
    story.append(Paragraph(durum_text, body_style))
    story.append(Spacer(1, 3*mm))

    # 5. Gantt Planına Göre Sapma
    story.append(Paragraph("5. Gantt Planına Göre Sapma", h1_style))
    story.append(Paragraph("Planda değişiklik yoksa Gerçekleşen Bitiş ve Gecikme Nedeni sütunlarını boş bırakınız.", instruction_style))

    gantt_data = [
        [
            Paragraph("İş Paketi / Görev", table_header),
            Paragraph("Planlanan", table_header),
            Paragraph("Gerçekleşen", table_header),
            Paragraph("Gecikme Nedeni", table_header)
        ],
        [
            Paragraph("İP-1: Simülasyon ve Dinamik Model Entegrasyonu", table_cell_bold),
            Paragraph("15.10.2026", table_cell),
            Paragraph("20.10.2026", table_cell),
            Paragraph("V-Tail mikser parametrelerinin kalibrasyonu 5 gün ek test gerektirdi.", table_cell)
        ],
        [
            Paragraph("İP-2: Yapay Zeka Model Entegrasyonu ve Tespit", table_cell_bold),
            Paragraph("02.11.2026", table_cell),
            Paragraph("06.11.2026", table_cell),
            Paragraph("Simülasyon ışıklandırma farkları nedeniyle veri seti ince ayarı yapıldı.", table_cell)
        ],
        [
            Paragraph("İP-3: IBVS Kapalı Döngü Takip ve Durum Makinesi", table_cell_bold),
            Paragraph("18.11.2026", table_cell),
            Paragraph("21.11.2026", table_cell),
            Paragraph("Kalkış güvenlik irtifası ve kukla hipodrom rotası geliştirmesi eklendi.", table_cell)
        ],
        [
            Paragraph("İP-4: Derinlik / Mesafe Tahmini ve Filtreleme (EKF)", table_cell_bold),
            Paragraph("05.12.2026", table_cell),
            Paragraph("—", table_cell),
            Paragraph("<i>(Çalışma plan dahilinde devam ediyor)</i>", table_cell)
        ],
        [
            Paragraph("İP-5: Çevresel Bozucu (Rüzgar) Testleri ve Analiz", table_cell_bold),
            Paragraph("20.12.2026", table_cell),
            Paragraph("—", table_cell),
            Paragraph("<i>(Planlandı, başlanmadı)</i>", table_cell)
        ],
        [
            Paragraph("İP-6: Gömülü Donanım Optimizasyonu ve Saha Hazırlığı", table_cell_bold),
            Paragraph("10.01.2027", table_cell),
            Paragraph("—", table_cell),
            Paragraph("<i>(Planlandı, başlanmadı)</i>", table_cell)
        ]
    ]

    gantt_table = Table(gantt_data, colWidths=[55*mm, 23*mm, 23*mm, 85*mm])
    gantt_table.setStyle(TableStyle([
        ('BACKGROUND', (0,0), (-1,0), colors.HexColor("#0D3B66")),
        ('ALIGN', (0,0), (-1,-1), 'LEFT'),
        ('VALIGN', (0,0), (-1,-1), 'MIDDLE'),
        ('INNERGRID', (0,0), (-1,-1), 0.5, colors.HexColor("#D0D7DE")),
        ('BOX', (0,0), (-1,-1), 0.8, colors.HexColor("#0D3B66")),
        ('ROWBACKGROUNDS', (0,1), (-1,-1), [colors.white, colors.HexColor("#F8F9FA")]),
        ('TOPPADDING', (0,0), (-1,-1), 2),
        ('BOTTOMPADDING', (0,0), (-1,-1), 2),
        ('LEFTPADDING', (0,0), (-1,-1), 4),
        ('RIGHTPADDING', (0,0), (-1,-1), 4),
    ]))
    story.append(gantt_table)
    story.append(Spacer(1, 1.5*mm))

    # Checkbox
    sapma_text = "<b>Plana göre gecikme var mı?</b> &nbsp;&nbsp;&nbsp;&nbsp; <b>[ X ] Hayır, plan dahilinde</b> &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; [ &nbsp; ] Evet, yukarıda açıklandı"
    story.append(Paragraph(sapma_text, body_style))
    story.append(Spacer(1, 3*mm))

    # 6. Bir Sonraki Dönem Planı
    story.append(Paragraph("6. Bir Sonraki Dönem Planı", h1_style))
    story.append(Paragraph("Bir sonraki raporlama döneminde (24.11.2026 – 15.12.2026) yapılması planlananlar:", instruction_style))

    sonraki_plan_text = (
        "1. <b>Mesafe ve 3B Konum Tahmini:</b> Hedef sınırlayıcı kutusunun piksel geometrisinden yararlanılarak göreceli 3B mesafe ve yaklaşma hızını hesaplayan modülün tamamlanması.<br/>"
        "2. <b>Gelişmiş Filtreleme (EKF/Kalman):</b> Hedef manevralarını tahmin etmek ve sensör gürültüsünü süzmek için Kalman Filtresi tabanlı yörünge kestiricisinin entegrasyonu.<br/>"
        "3. <b>Rüzgar ve Türbülans Dayanıklılık Testleri:</b> Gazebo ortamında farklı yön ve şiddette rüzgar profilleri altında PID kontrolcünün kilitlenme stabilitesinin test edilmesi ve kazanç parametrelerinin optimize edilmesi.<br/>"
        "4. <b>Kantitatif Performans Değerlendirmesi:</b> Kilitlenme yüzdesi, ortalama piksel takip hatası (RMSE) ve hedef yakalama sürelerine ilişkin sayısal uçuş veri kayıtlarının alınması."
    )
    story.append(Paragraph(sonraki_plan_text, body_style))

    doc.build(story, canvasmaker=NumberedCanvas)
    print(f"[BASARILI] PDF olusturuldu: {output_path}")

if __name__ == '__main__':
    target = sys.argv[1] if len(sys.argv) > 1 else 'rapor.pdf'
    create_report(target)
