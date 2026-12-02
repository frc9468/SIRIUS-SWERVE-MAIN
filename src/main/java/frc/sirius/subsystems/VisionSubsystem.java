package frc.sirius.subsystems;

import edu.wpi.first.math.filter.MedianFilter;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Limelight → Hub MERKEZİ.
 *
 * 2026 Hub'ın her yüzünde 2 etiket var: biri yüzün ortasında, biri 35,5 cm yanında. Etikete nişan
 * almak topu kenara gönderir. Bu yüzden Limelight'ın saha konumundan (botpose_wpiblue, MegaTag)
 * Hub merkezine açı ve mesafe hesaplanır. Saha konumu yoksa eski yöntem (etikete tx) kullanılır.
 *
 * Mesafe = robot merkezi → Hub merkezi (m). Atış tablosu bu mesafeye göre.
 */
public class VisionSubsystem extends SubsystemBase {
  private static final String TABLO = "limelight";
  private static final int PIPELINE = 0;
  private static final double TX_OFFSET_DEG = 0.0; // atış hep sağa/sola kaçıyorsa: + sağa kaydırır
  private static final double HIZA_TOLERANSI_DEG = 1.5;
  private static final double DEVAM_TOLERANSI_DEG = 3.0; // atış başladıktan sonra
  private static final double VERI_ZAMAN_ASIMI_S = 0.5;
  /** Eski yöntemde (saha konumu yokken) etiket mesafesine eklenen yaklaşık yüz→merkez payı. */
  private static final double YUZ_MERKEZ_PAYI_M = 0.60;

  // 2026-rebuilt-welded.json'dan (WPILib): Hub merkezleri, wpiblue koordinatı (m)
  private static final double KIRMIZI_HUB_X = 11.915;
  private static final double MAVI_HUB_X = 4.626;
  private static final double HUB_Y = 4.035;

  private static final int[] KIRMIZI_HUB_TAGLERI = {2, 3, 4, 5, 8, 9, 10, 11};
  private static final int[] MAVI_HUB_TAGLERI = {18, 19, 20, 21, 24, 25, 26, 27};
  private static final int[] TUM_HUB_TAGLERI =
      {2, 3, 4, 5, 8, 9, 10, 11, 18, 19, 20, 21, 24, 25, 26, 27};
  private static final boolean VARSAYILAN_KIRMIZI = true;

  private final NetworkTable tablo = NetworkTableInstance.getDefault().getTable(TABLO);
  private final MedianFilter filtre = new MedianFilter(5);
  private final Timer filtreYazZamani = new Timer();

  private boolean bagli = false;
  private boolean hedefVar = false;
  private boolean kirmiziHub = VARSAYILAN_KIRMIZI;
  private boolean fmsVar = false;
  private int[] gecerliTagler = TUM_HUB_TAGLERI;
  private double tx = 0;
  private double mesafe = Double.NaN;
  private String durum = "";
  private String yontem = "-";

  private long sonTlZaman = -1;

  /** Saha konumu dinleyicisi: (poz, zaman s, ort. etiket mesafesi m, etiket sayısı). */
  public interface KonumAlici {
    void accept(edu.wpi.first.math.geometry.Pose2d poz, double zaman, double mesafe, int sayi);
  }

  private KonumAlici konumAlici;
  private java.util.function.IntConsumer yuzAlici;

  public void setYuzAlici(java.util.function.IntConsumer a) {
    yuzAlici = a;
  }

  public void setKonumAlici(KonumAlici a) {
    konumAlici = a;
  }
  private int kareNo = 0;
  // 11-27 Rasi "hizalamada sürekli kafasını sağa sola çeviriyor": atışta Limelight yönü ara ara 3-8° saçıyor,
  // bazen tamamen ters (-132° yerine 145°). Bu kareler nişanı ve konum kestiricisini zıplatıyordu (ölçüm: atışta
  // gyro ±6° salınım). Kamera yönü kestiricinin (gyro tabanlı) yönünden YON_TUTARSIZ_DEG'den fazla saparsa kare
  // atılır: nişan hedefi güncellenmez, konum kestiricisine verilmez. Üst üste YENIDEN_ESITLE kare tutarsızsa
  // (kestiricinin kendisi yanlışsa) kabul edilir.
  private static final double YON_TUTARSIZ_DEG = 5.0;
  private static final int YENIDEN_ESITLE = 15;
  private int iyiKareNo = 0;
  private int tutarsizSayac = 0;
  private int atilanKare = 0;
  private double gecikmeS = 0;

  public VisionSubsystem() {
    edu.wpi.first.wpilibj.Preferences.initString("Vision/Ittifak", "OTOMATIK"); // 11-27 KIRMIZI/MAVI zorlar
    edu.wpi.first.wpilibj.Preferences.initBoolean("Vision/MegaTag2", true); // [GELISTIRME 11-27] varsayılan kapalı
    filtreYazZamani.start();
    ittifakiGuncelle();
    hubDurumuGuncelle();
    tagFiltresiniYaz();
  }

  /**
   * Maçta (FMS bağlı) yalnız kendi Hub'ımızın etiketleri. Antrenmanda iki Hub'ın etiketleri de
   * kabul edilir; hangi Hub'a nişan alınacağı görülen etiketten anlaşılır.
   */
  private void ittifakiGuncelle() {
    boolean fms = DriverStation.isFMSAttached();
    boolean kirmizi = DriverStation.getAlliance()
        .map(a -> a == Alliance.Red)
        .orElse(VARSAYILAN_KIRMIZI);
    int[] yeni = fms ? (kirmizi ? KIRMIZI_HUB_TAGLERI : MAVI_HUB_TAGLERI) : TUM_HUB_TAGLERI;
    if (yeni != gecerliTagler || fms != fmsVar) {
      gecerliTagler = yeni;
      fmsVar = fms;
      tagFiltresiniYaz();
    }
    // 11-27 Rasi: "mavide de kırmızıya hizalanıyordu". Sebep: FMS yokken kirmiziHub varsayılan KIRMIZI başlıyordu;
    // etiket görmeden konuma göre nişan (otonom başı, sırtı dönük) kırmızı hub'a dönüyordu. Öncelik:
    // (1) panodan zorlama Vision/Ittifak = KIRMIZI/MAVI, (2) FMS ittifakı, (3) FMS yokken: görülen etiketin hub'ı
    // (atölyede tek hub var), hiç etiket görülmediyse DS'de seçili ittifak (artık sabit "kırmızı" değil).
    String zor = edu.wpi.first.wpilibj.Preferences.getString("Vision/Ittifak", "OTOMATIK").trim().toUpperCase();
    if (zor.startsWith("K") || zor.startsWith("R")) {
      kirmiziHub = true;
      ittifakKaynak = "PANO";
    } else if (zor.startsWith("M") || zor.startsWith("B")) {
      kirmiziHub = false;
      ittifakKaynak = "PANO";
    } else if (fms) {
      kirmiziHub = kirmizi;
      ittifakKaynak = "FMS";
    } else if (!etiketleIttifak) {
      kirmiziHub = kirmizi; // DS ittifakı (yoksa VARSAYILAN), ilk etiket görülene kadar
      ittifakKaynak = "DS";
    } else {
      ittifakKaynak = "ETIKET";
    }
    SmartDashboard.putString("Vision/Ittifak kaynagi", ittifakKaynak);
  }

  private boolean etiketleIttifak = false; // FMS yokken bir hub etiketi görüldü mü

  // ---------------- 11-27 Hub aktif/pasif göstergesi (REBUILT oyun kuralı, el kitabı Tablo 6-2/6-3) ----------------
  // Teleop 2:20: 2:20-2:10 ikisi aktif, Shift1 2:10-1:45, Shift2 1:45-1:20, Shift3 1:20-0:55, Shift4 0:55-0:30, son 0:30
  // ikisi aktif. FMS game data 'R'/'B' = otonomu kazanan ittifak; onun hub'ı Shift 1 ve 3'te PASİF. Veri yoksa (otonomdan
  // ~3 sn sonra gelir) AKTİF varsayılır (WPILib örneğiyle aynı). Pasif hub'a atılan top puan almaz.
  private void hubDurumuGuncelle() {
    String gd = DriverStation.getGameSpecificMessage();
    double t = DriverStation.getMatchTime(); // teleop: kalan saniye
    boolean teleop = DriverStation.isTeleopEnabled();
    boolean aktif = true;
    double degisime = -1;
    if (teleop && gd != null && !gd.isEmpty() && t >= 0) {
      char k = Character.toUpperCase(gd.charAt(0));
      boolean bizKazandik = (k == 'R') == kirmiziHub; // hub rengi = ittifakımız
      int shift = t > 130 ? 0 : t > 105 ? 1 : t > 80 ? 2 : t > 55 ? 3 : t > 30 ? 4 : 0;
      if (shift != 0) {
        boolean tekShift = shift % 2 == 1;
        aktif = bizKazandik ? !tekShift : tekShift;
        double[] sinir = {130, 105, 80, 55, 30};
        degisime = t - sinir[shift];
      } else if (t > 130) {
        degisime = t - 130;
      }
    }
    SmartDashboard.putBoolean("Surucu/HUB AKTIF", aktif);
    SmartDashboard.putNumber("Surucu/Hub degisimine sn", Math.round(degisime));
  }
  private String ittifakKaynak = "ETIKET";

  private void tagFiltresiniYaz() {
    double[] d = new double[gecerliTagler.length];
    for (int i = 0; i < gecerliTagler.length; i++) {
      d[i] = gecerliTagler[i];
    }
    tablo.getEntry("fiducial_id_filters_set").setDoubleArray(d);
    filtreYazZamani.restart();
  }

  private static boolean icinde(int[] liste, int id) {
    for (int t : liste) {
      if (t == id) {
        return true;
      }
    }
    return false;
  }

  private static final double IVME_SINIR = 1.2; // m/s²
  private double ivme = 0;
  private boolean sabitHareket = true;
  // İvme 0,4 s boyunca sınırın altında kalmadan "sabit" sayılmaz (kalkıştaki ilk toplar kaçıyordu)
  private final edu.wpi.first.math.filter.Debouncer sabitFiltre =
      new edu.wpi.first.math.filter.Debouncer(0.4,
          edu.wpi.first.math.filter.Debouncer.DebounceType.kRising);
  private edu.wpi.first.math.geometry.Translation2d oncekiHiz =
      new edu.wpi.first.math.geometry.Translation2d();
  private final edu.wpi.first.math.filter.LinearFilter ivmeFiltre =
      edu.wpi.first.math.filter.LinearFilter.movingAverage(6);

  @Override
  public void periodic() {
    // [GELISTIRME 11-27] MegaTag2 için robot yönünü her döngüde Limelight'a ver (saha çerçevesi, derece)
    if (poz != null && pozGecerli.getAsBoolean()) {
      tablo.getEntry("robot_orientation_set").setDoubleArray(
          new double[] {poz.get().getRotation().getDegrees(), 0, 0, 0, 0, 0});
    }
    var h = sahaHizi.get();
    ivme = ivmeFiltre.calculate(h.minus(oncekiHiz).getNorm() / 0.02);
    oncekiHiz = h;
    sabitHareket = sabitFiltre.calculate(ivme < IVME_SINIR);
    SmartDashboard.putNumber("Atis/Ivme", ivme);
    tablo.getEntry("pipeline").setNumber(PIPELINE);

    ittifakiGuncelle();
    hubDurumuGuncelle();
    if (filtreYazZamani.hasElapsed(1.0)) {
      tagFiltresiniYaz();
    }

    long tlZaman = tablo.getEntry("tl").getLastChange();
    long yasUs = RobotController.getFPGATime() - tlZaman;
    bagli = tablo.getEntry("tl").exists() && yasUs < VERI_ZAMAN_ASIMI_S * 1e6;

    if (tlZaman != sonTlZaman) {
      sonTlZaman = tlZaman;
      kareNo++;
      gecikmeS = (tablo.getEntry("tl").getDouble(0) + tablo.getEntry("cl").getDouble(0)) / 1000.0;
    }

    boolean tv = tablo.getEntry("tv").getDouble(0) == 1;
    int tid = (int) tablo.getEntry("tid").getDouble(-1);
    boolean dogruTag = icinde(gecerliTagler, tid);
    hedefVar = bagli && tv && dogruTag;

    if (!bagli) {
      durum = "Limelight verisi yok (kablo, IP, takım numarası)";
    } else if (!tv) {
      durum = "Etiket görünmüyor";
    } else if (!dogruTag) {
      durum = "Hub etiketi değil, ID: " + tid;
    } else {
      durum = "OK";
    }

    double hamMesafe = Double.NaN;
    if (hedefVar) {
      if (!fmsVar && !ittifakKaynak.equals("PANO")) {
        kirmiziHub = icinde(KIRMIZI_HUB_TAGLERI, tid); // FMS yok: görülen etiketin Hub'ı
        etiketleIttifak = true;
      }
      double hubX = kirmiziHub ? KIRMIZI_HUB_X : MAVI_HUB_X;

      // botpose_wpiblue: [x, y, z, roll, pitch, yaw(derece), gecikme, etiket sayısı, ...]
      double[] bp = tablo.getEntry("botpose_wpiblue").getDoubleArray(new double[0]);
      boolean konumVar = bp.length >= 8 && bp[7] >= 1 && (bp[0] != 0 || bp[1] != 0);
      if (konumVar && poz != null && pozGecerli.getAsBoolean()) {
        double fark = Math.abs(normalize(bp[5] - poz.get().getRotation().getDegrees()));
        if (fark > YON_TUTARSIZ_DEG && ++tutarsizSayac < YENIDEN_ESITLE) {
          atilanKare++;
          SmartDashboard.putNumber("Vision/Atilan kare", atilanKare);
          return; // bu kare yok sayılır: tx, mesafe ve kare numarası eski değerinde kalır
        }
        if (fark <= YON_TUTARSIZ_DEG) {
          tutarsizSayac = 0;
        }
      }
      iyiKareNo = kareNo;
      // [GELISTIRME 11-27] MegaTag2 — yön tutarlılık kapısından SONRA (kapı MegaTag1 yönüyle karar verir; böylece
      // kestiricinin yönü yanlış başlarsa 15 kare sonra MegaTag1 ile yeniden eşitlenebilir).
      // (Limelight resmi önerisi, 6328): robot yönü kameradan değil gyrodan gelir,
      // Limelight yalnız konumu çözer. MegaTag1'in etiket başına yön gürültüsü (atışta 3-8°, ara ara ters)
      // tamamen ortadan kalkar. Yön kaynağı = konum kestiricisinin yönü (gyro + ilk kamera eşitlemesi).
      if (edu.wpi.first.wpilibj.Preferences.getBoolean("Vision/MegaTag2", true) && poz != null
          && pozGecerli.getAsBoolean() && tutarsizSayac < YENIDEN_ESITLE) { // yeniden eşitlemede MegaTag1 yönü geçsin
        double[] bp2 = tablo.getEntry("botpose_orb_wpiblue").getDoubleArray(new double[0]);
        if (bp2.length >= 10 && bp2[7] >= 1 && (bp2[0] != 0 || bp2[1] != 0)) {
          bp = bp2.clone();
          bp[5] = poz.get().getRotation().getDegrees();
        }
      }
      konumVar = bp.length >= 8 && bp[7] >= 1 && (bp[0] != 0 || bp[1] != 0);
      if (konumVar && yuzAlici != null) {
        yuzAlici.accept(tid);
      }
      if (konumVar && bp.length >= 10 && bp[9] < 5.0 && konumAlici != null) {
        konumAlici.accept(new edu.wpi.first.math.geometry.Pose2d(bp[0], bp[1],
            edu.wpi.first.math.geometry.Rotation2d.fromDegrees(bp[5])),
            edu.wpi.first.wpilibj.Timer.getFPGATimestamp() - bp[6] / 1000.0, bp[9], (int) bp[7]);
      }
      // Tek etiketle MegaTag1 konumu zıplayabilir (yön belirsizliği): konum kestiricisi (teker + gyro +
      // kamera) hazırsa mesafe ve nişan ondan alınır. İki+ etikette Limelight konumu doğrudan kullanılır.
      boolean tekEtiket = konumVar && bp[7] < 2 && poz != null && pozGecerli.getAsBoolean();
      double ortaTx = Double.NaN;
      if (konumVar) {
        double rx = tekEtiket ? poz.get().getX() : bp[0];
        double ry = tekEtiket ? poz.get().getY() : bp[1];
        ortaTx = ortaEtiketTx(tid, rx, ry);
      }
      if (tekEtiket) {
        tx = pozAciHataDeg();
        hamMesafe = pozMesafeM();
        yontem = "KONUM (1 etiket)";
      } else if (konumVar) {
        double[] sh = sanalHub(bp[0], bp[1]);
        double dx = sh[0] - bp[0];
        double dy = sh[1] - bp[1];
        double hubYonDeg = Math.toDegrees(Math.atan2(dy, dx));
        // tx > 0 = hedef sağda (Limelight işaretiyle aynı)
        tx = normalize(bp[5] - hubYonDeg) - TX_OFFSET_DEG + nisanAyariDeg();
        hamMesafe = Math.hypot(dx, dy);
        yontem = "MERKEZ (" + (int) bp[7] + " etiket)";
      }
      if (konumVar && !Double.isNaN(ortaTx)) {
        double konumTx = tx;
        tx = ortaTx - TX_OFFSET_DEG + nisanAyariDeg();
        SmartDashboard.putNumber("Vision/Yon duzeltme", tx - konumTx);
        yontem = yontem + " + orta etiket " + tid;
      } else if (konumVar) {
        // (konum yöntemi geçerli)
      } else {
        tx = tablo.getEntry("tx").getDouble(0) - TX_OFFSET_DEG + nisanAyariDeg();
        double[] pose = tablo.getEntry("targetpose_cameraspace").getDoubleArray(new double[0]);
        if (pose.length >= 3) {
          double d = Math.sqrt(pose[0] * pose[0] + pose[1] * pose[1] + pose[2] * pose[2]);
          hamMesafe = d > 0.05 ? d + YUZ_MERKEZ_PAYI_M : Double.NaN;
        }
        yontem = "ETIKET (yedek)";
      }
      // Saçma değerleri at (sahada en fazla ~10 m atış)
      if (!Double.isNaN(hamMesafe) && (hamMesafe < 0.3 || hamMesafe > 10)) {
        hamMesafe = Double.NaN;
      }
      mesafe = Double.isNaN(hamMesafe) ? Double.NaN : filtre.calculate(hamMesafe);
    } else {
      tx = 0;
      mesafe = Double.NaN;
      yontem = "-";
      filtre.reset();
    }

    SmartDashboard.putBoolean("Vision/Bagli", bagli);
    SmartDashboard.putBoolean("Vision/Hedef var", hedefVar);
    SmartDashboard.putBoolean("Vision/Hizali", hizaliMi());
    SmartDashboard.putString("Vision/Durum", durum);
    SmartDashboard.putString("Vision/Yontem", yontem);
    SmartDashboard.putString("Vision/Hub ittifak", kirmiziHub ? "KIRMIZI" : "MAVI");
    SmartDashboard.putNumber("Vision/Gorulen tag ID", tid);
    SmartDashboard.putNumber("Vision/tx", tx);
    SmartDashboard.putNumber("Vision/Mesafe m", Double.isNaN(mesafe) ? -1 : mesafe);
  }

  private static double normalize(double deg) {
    double d = deg % 360.0;
    if (d > 180) {
      d -= 360;
    } else if (d < -180) {
      d += 360;
    }
    return d;
  }

  public boolean hedefVarMi() {
    return hedefVar;
  }

  /** Hub merkezi robotun önünün sağındaysa pozitif (derece). */
  /** 11-26: Limelight'ın ham yatay açısı (konum kestirimine bağlı değil); Aim/HamTx açıkken nişan bunu kullanır. */
  public double getHamTxDeg() {
    return tablo.getEntry("tx").getDouble(0) - TX_OFFSET_DEG + nisanAyariDeg();
  }

  public double getTxDeg() {
    return tx;
  }

  // Konum kestiricisi (teker + gyro + kamera): etiket görünmese de Hub'a yön ve mesafe verir
  private java.util.function.Supplier<edu.wpi.first.math.geometry.Pose2d> poz;
  private java.util.function.BooleanSupplier pozGecerli = () -> false;

  public void setPozKaynagi(java.util.function.Supplier<edu.wpi.first.math.geometry.Pose2d> p,
      java.util.function.BooleanSupplier gecerli) {
    poz = p;
    pozGecerli = gecerli;
  }

  // Sürerken atış: top robotun hızını taşır. Nişan "sanal Hub"a alınır: Hub - hız × uçuş süresi.
  private java.util.function.Supplier<edu.wpi.first.math.geometry.Translation2d> sahaHizi =
      () -> new edu.wpi.first.math.geometry.Translation2d();

  public void setSahaHizi(
      java.util.function.Supplier<edu.wpi.first.math.geometry.Translation2d> h) {
    sahaHizi = h;
  }

  /** Uçuş süresi tahmini (s), mesafeye göre. Preferences Atis/UcusSabit + Atis/UcusEgim × m. */
  private static double ucusSuresi(double m) {
    frc.sirius.Ayar.ilkDouble("Atis/UcusSabitS", 0.35);
    frc.sirius.Ayar.ilkDouble("Atis/UcusEgimSm", 0.40);
    return edu.wpi.first.wpilibj.Preferences.getDouble("Atis/UcusSabitS", 0.35)
        + edu.wpi.first.wpilibj.Preferences.getDouble("Atis/UcusEgimSm", 0.40) * m;
  }

  /** Sanal Hub: gerçek merkezden robot hızı × uçuş süresi kadar geride (wpiblue). */
  // Her pota yüzünün ORTA etiketi (wpiblue x, y): resmi 2026 haritası. Hub merkezi bunların tam
  // arkasında. id, x, y
  private static final double[][] ORTA_ETIKETLER = {
      // 11-01 ETKINLIK SAHASI: mavi ön yüzde 25 ORTADA, 26 sağda (resmi haritada 26 ortada). Limelight
      // haritası da buna göre (rebuilt2026_etkinlik.fmap). Resmi sahada {26, 4.022, 4.035} yapın.
      {25, 4.022, 4.035}, {20, 5.229, 4.035}, {21, 4.626, 4.638}, {18, 4.626, 3.431},
      {10, 12.519, 4.035}, {4, 11.312, 4.035}, {2, 11.915, 4.638}, {5, 11.915, 3.431}};

  /**
   * 11-01 Q18-Q20 (mavi): Limelight konumunun YÖNÜ ~4° kayıktı (robot potanın sağına bakıyordu),
   * ama kameranın etiketi gördüğü açı (tx) doğruydu. Orta etiket görünüyorsa nişan doğrudan o
   * açıdan alınır; konum yalnız etiket ile hub merkezi arasındaki küçük geometrik farkı (yön
   * hatasından bağımsız) hesaplamak için kullanılır. Orta etiket yoksa NaN.
   */
  private double ortaEtiketTx(int id, double rx, double ry) {
    for (double[] e : ORTA_ETIKETLER) {
      if ((int) e[0] != id) {
        continue;
      }
      boolean kirmiziEtiket = e[1] > 8.27;
      if (kirmiziEtiket != kirmiziHub) {
        return Double.NaN;
      }
      double[] sh = sanalHub(rx, ry);
      double etiketYon = Math.toDegrees(Math.atan2(e[2] - ry, e[1] - rx));
      double hubYon = Math.toDegrees(Math.atan2(sh[1] - ry, sh[0] - rx));
      // tx: + = sağda. Hub etiketten daha solda (CCW) ise tx küçülür.
      return tablo.getEntry("tx").getDouble(0) - normalize(hubYon - etiketYon);
    }
    return Double.NaN;
  }

  private double[] sanalHub(double rx, double ry) {
    double hx = kirmiziHub ? KIRMIZI_HUB_X : MAVI_HUB_X;
    double hy = HUB_Y;
    var v = sahaHizi.get();
    double t = ucusSuresi(Math.hypot(hx - rx, hy - ry));
    return new double[] {hx - v.getX() * t, hy - v.getY() * t};
  }

  /** Etiket görünmüyor ama robot sahadaki yerini biliyor. */
  public boolean pozHedefVarMi() {
    return !hedefVar && poz != null && pozGecerli.getAsBoolean();
  }

  /**
   * Sahada nişan ayarı (MAÇ ekranı "NİŞAN AYARI"): + yazılırsa toplar SAĞA kayar, - ise SOLA.
   * Tüm nişan yöntemlerine (etiket, konum) aynı şekilde eklenir.
   */
  public static double nisanAyariDeg() {
    frc.sirius.Ayar.ilkDouble("Atis/NisanSagDeg", 0);
    return edu.wpi.first.math.MathUtil.clamp(
        edu.wpi.first.wpilibj.Preferences.getDouble("Atis/NisanSagDeg", 0), -8, 8);
  }

  /** Konuma göre Hub merkezi açı hatası (tx gibi: + = hedef sağda), nişan ayarı dahil. */
  public double pozAciHataDeg() {
    return pozAciHamDeg() + nisanAyariDeg();
  }

  private double pozAciHamDeg() {
    var p = poz.get();
    double[] sh = sanalHub(p.getX(), p.getY());
    double yon = Math.toDegrees(Math.atan2(sh[1] - p.getY(), sh[0] - p.getX()));
    return normalize(p.getRotation().getDegrees() - yon) - TX_OFFSET_DEG;
  }

  /**
   * Robot kayarken Hub yönünün değişim hızı (rad/s, + = sola). Nişan buna ileri besleme yapar,
   * böylece arkadan yetişmeye çalışmaz. Konum yoksa 0.
   */
  public double hedefAciHiziRadS() {
    if (poz == null || !pozGecerli.getAsBoolean()) {
      return 0;
    }
    var p = poz.get();
    double[] sh = sanalHub(p.getX(), p.getY());
    double rx = sh[0] - p.getX();
    double ry = sh[1] - p.getY();
    double r2 = rx * rx + ry * ry;
    if (r2 < 0.25) {
      return 0;
    }
    var v = sahaHizi.get();
    return (-rx * v.getY() + ry * v.getX()) / r2;
  }

  public double pozMesafeM() {
    var p = poz.get();
    double[] sh = sanalHub(p.getX(), p.getY());
    return Math.hypot(sh[0] - p.getX(), sh[1] - p.getY());
  }

  /** Robot merkezi → Hub merkezi (m). Etiket yoksa konumdan; o da yoksa NaN. */
  public double getMesafeM() {
    if (!Double.isNaN(mesafe)) {
      return mesafe;
    }
    return pozHedefVarMi() ? pozMesafeM() : Double.NaN;
  }

  /** Besleme izni: etiket varsa ona hizalı mı, yoksa konuma göre hizalı mı, ikisi de yoksa serbest. */
  public boolean atisIcinHizaliMi() {
    // 10-31 videoda: robot kalkarken/yavaşlarken atılan ilk toplar dışarı gidiyordu. Hız oturmadan atma.
    if (!sabitHareket) {
      return false;
    }
    if (hedefVar) {
      return hizaliMi();
    }
    if (pozHedefVarMi()) {
      return Math.abs(pozAciHataDeg()) < 2.0;
    }
    return true;
  }

  /**
   * Atış sürerken besleme devam etsin mi: ivme sakin ve nişan biraz daha geniş toleransta. Eskiden
   * yalnız ilk top kontrol ediliyordu; sürücü atarken yön değiştirince toplar savruluyordu.
   */
  public boolean atisaDevamMi() {
    if (!sabitHareket) {
      return false;
    }
    if (hedefVar) {
      return Math.abs(tx) < DEVAM_TOLERANSI_DEG;
    }
    if (pozHedefVarMi()) {
      return Math.abs(pozAciHataDeg()) < DEVAM_TOLERANSI_DEG + 0.5;
    }
    return true;
  }

  public boolean hizaliMi() {
    return hedefVar && Math.abs(tx) < HIZA_TOLERANSI_DEG;
  }

  public int getKareNo() {
    return iyiKareNo;
  }

  public double getGecikmeS() {
    return gecikmeS;
  }
}
