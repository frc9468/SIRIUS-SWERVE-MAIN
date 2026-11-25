package frc.sirius.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class UpperMechanismSubsystem extends SubsystemBase {
  // ---------------- CAN ID'leri ----------------
  private static final int FEEDER_LEFT_ID = 8;    // shooter besleme (lider)
  private static final int FEEDER_RIGHT_ID = 31;  // shooter besleme (8'i takip eder)
  private static final int SHOOTER_ID = 2;        // atma motoru (lider)
  private static final int SHOOTER2_ID = 3;       // atma motoru 2 (2'yi takip eder)
  private static final int ROLLER_ID = 9;         // alma rollerı
  private static final int CONVEYOR_ID = 19;      // roller → besleme konveyörü
  private static final int ARM_ID = 28;           // intake açma motoru (NEO, 5:1 4:1 4:1)

  // ---------------- Hızlar (yön ters ise işareti çevir) ----------------
  // Roller: POZİTİF = topu içeri alır (LT). Ters dönüyorsa işareti çevir.
  private static final double ROLLER_SPEED = 1;
  private static final double CONVEYOR_SPEED = 0.6;         // topu besleme kısmına iter (atış)
  private static final double CONVEYOR_INTAKE_SPEED = 0.6;  // LT ile alırken konveyör hızı
  private static final double FEED_SPEED = -0.5;            // shooter besleme (atış)
  private static final double SHOOTER_DIR = -1.0;

  // ---------------- B tuşu: sabit güçle atış ----------------
  private static final double B_SHOOTER_GUC = 0.8;          // 0-1 arası, yön SHOOTER_DIR ile
  private static final boolean B_BESLEME = true;            // false: sadece shooter döner
  private static final double B_BESLEME_GECIKME_S = 0.8;    // shooter hızlansın diye bekleme

  // ---------------- RT: mesafeye göre atış ----------------
  private static final double MESAFE_HAFIZA_S = 2.0; // etiket kaybolursa son mesafe bu kadar tutulur
  // Tablodan gelen RPM bu çarpanla büyütülür (1.18 = %18 daha güçlü). Tabloyu kendi
  // ölçümlerinle kalibre edince 1.0 yap, yoksa çarpan iki kere uygulanır.
  private static final double RPM_CARPANI = 1.0; // 10-31: tablo yeniden ölçülüyor, çarpan yok
  private static final double MAX_HEDEF_RPM = 5400;  // NEO serbest hızı ~5676, üstüne çıkamaz

  // ---------------- Kol: D-pad yukarı ile bir kez iner ----------------
  private static final double ARM_REDUKSIYON = 5.0 * 4.0 * 4.0; // 80:1
  private static final double ARM_ACMA_DEG = 85.0;     // kolun dönmesi gereken açı
  private static final double ARM_YON = 1.0;           // kol YANLIŞ yöne gidiyorsa -1.0 yap
  private static final double ARM_KP = 0.02;           // derece başına güç (0-1)
  private static final double ARM_MAX_GUC = 0.40;
  private static final double ARM_MIN_GUC = 0.06;      // sürtünmeyi aşsın diye alt sınır
  private static final double ARM_TOLERANS_DEG = 3.0;
  private static final double ARM_ZAMAN_ASIMI_S = 3.0; // hedefe varamazsa durur
  // 10-31: kod yeniden başlarsa kol aşağıdayken "yukarıda" sanılır; tekrar basınca zincir zorlanır.
  // Koruma: akım bu değeri ARM_ZORLANMA_S boyunca aşarsa kol hemen durur.
  private static final double ARM_ZORLANMA_A = 15.0;
  private static final double ARM_ZORLANMA_S = 0.15;

  // ---------------- Kol ince ayar: D-pad sağ (+) / sol (-) ----------------
  private static final double ARM_ITME_DEG = 8.0;         // her basışta kol açısı değişimi
  private static final double ARM_ITME_MAX_GUC = 0.20;    // ince ayarda yavaş hareket
  private static final double ARM_ITME_MIN_GUC = 0.04;
  private static final double ARM_ITME_TOLERANS_DEG = 0.5;
  private static final double ARM_ITME_ZAMAN_ASIMI_S = 1.0;

  // ---------------- Shooter hız kontrolü ----------------
  // 10-31: P tek başına hedefin altında kalıyordu (hazır olmuyor / kısa atıyordu).
  // kS + kV ileri besleme + P + I (kalıcı hatayı sıfırlar) + büyük açıkta tam güç (top sonrası toparlanma).
  private static final double SHOOTER_KS = 0.15;              // V, sürtünme
  private static final double SHOOTER_KV = 12.0 / 5676.0;     // V / rpm
  // 11-01 gece (simülasyonla): "ileri geri" dağılmanın kökü eski hazır penceresiydi. Atış başladıktan
  // 1,5 s sonra pencere %6'ya açılıyordu → 3. toptan sonrası %6'ya kadar hızlı/yavaş çıkıyordu
  // (menzilde ±30 cm). Yaklaşırken volan hedefin üstünde kalıp yine pencereye giriyordu → uzun.
  // Şimdi: her top hedefin -%2,5 / +%1,5 aralığında çıkar; dışına çıkınca besleme durur, bekler.
  private static final double SHOOTER_KP = 0.02;              // V / rpm (hedefin altında) — sim: 0.008 yavaş toparlanıyordu
  private static final double SHOOTER_KP_FREN = 0.025;        // V / rpm (hedefin üstünde: yavaşla)
  private static final double SHOOTER_KI = 0.004;             // V / (rpm·s), yalnız hedefe yakınken
  private static final double SHOOTER_I_MAX_V = 1.5;
  private static final double BANG_ORAN = 0.03;   // hedefin %3'ünden fazla düşükse 12 V (top sonrası hızlı toparlanma)
  private static final double BANG_MIN_RPM = 90;
  private static final double HAZIR_ALT_ORAN = 0.025;  // hedefin bu kadar altına kadar "hazır"
  private static final double HAZIR_ALT_MIN = 45;      // enkoder çözünürlüğü ~45 rpm, en az bir adım
  private static final double HAZIR_UST_ORAN = 0.015;  // hedefin üstü: uzun gitmesin diye dar
  private static final double HAZIR_UST_MIN = 30;
  private static final double DUR_ALT_ORAN = 0.03;     // beslerken bundan fazla düşerse sıradaki top bekler
  private static final double DUR_UST_ORAN = 0.02;     // beslerken bundan fazla hızlıysa (yaklaşırken) bekler
  private static final double HAZIR_BEKLE_S = 0.08;    // pencerede bu kadar kalınca besle
  // 10-31 sahada: "biri uzun biri kısa". Atıcıya yaslanan top yavaş tekerle yarım hızlanıyordu.
  // Hızlanırken ve her top sonrası besleme kısa süre TERS döner, top atıcıdan uzaklaşır.
  private static final double GERI_CEK_HIZ = 0.3;   // besleme ters (FEED_SPEED'in tersi yönde)
  private static final double GERI_CEK_ILK_S = 0.4; // atış başında

  private final SparkMax feederLeft = new SparkMax(FEEDER_LEFT_ID, MotorType.kBrushless);
  private final SparkMax feederRight = new SparkMax(FEEDER_RIGHT_ID, MotorType.kBrushless);
  private final SparkMax shooter = new SparkMax(SHOOTER_ID, MotorType.kBrushless);
  private final SparkMax shooter2 = new SparkMax(SHOOTER2_ID, MotorType.kBrushless);
  private final SparkMax roller = new SparkMax(ROLLER_ID, MotorType.kBrushless);
  private final SparkMax conveyor = new SparkMax(CONVEYOR_ID, MotorType.kBrushless);
  private final SparkMax arm = new SparkMax(ARM_ID, MotorType.kBrushless);

  // Mesafe (Vision/Mesafe m) -> RPM. ÖRNEK DEĞERLER: kendi ölçümlerinle değiştir.
  private final InterpolatingDoubleTreeMap rpmTablosu = new InterpolatingDoubleTreeMap();

  private final Debouncer hazirFiltre = new Debouncer(HAZIR_BEKLE_S, DebounceType.kRising);
  private final Timer sonDurusZaman = new Timer();
  // Top kaydı (sahada ne olduğunu görmek için): her topun çıkış hızı / hedefi / mesafesi
  private int topSayisi = 0;
  private final StringBuilder topKaydi = new StringBuilder();
  private double sonOlculen = 0; // son 3 döngünün en yükseği (top düşüşü 2 örneğe yayılabiliyor)
  private final double[] olcGecmis = new double[3];
  private final double[] hazirGecmis = new double[4];
  private int hazirSira = 0;
  private int olcSira = 0;
  private boolean besleniyor = false;
  private boolean atisAktif = false;
  private double shooterI = 0;
  private boolean beslemeBekliyor = false;
  private boolean beslemeKapali = false; // test: atıcı döner, top beslenmez
  private final Timer geriCekZaman = new Timer();
  private final Timer atisSuresi = new Timer();
  private double geriCekSure = 0;

  // Son görülen vision mesafesi
  private double sonMesafe = Double.NaN;
  private double sonMesafeZamani = -100;

  // B tuşu zamanlayıcısı
  private final Timer bZaman = new Timer();

  // Kol durumu
  private enum KolDurum { KAPALI, ACILIYOR, ACILDI }

  private KolDurum kolDurum = KolDurum.KAPALI;
  private boolean kolHata = false;
  private final Timer kolZaman = new Timer();
  private final Debouncer kolTamamFiltre = new Debouncer(0.2, DebounceType.kRising);
  private final Debouncer kolZorlanma = new Debouncer(ARM_ZORLANMA_S, DebounceType.kRising);

  // Kol ince ayar hedefi (null = ince ayar yok)
  private Double itmeHedefDeg = null;
  private final Timer itmeZaman = new Timer();

  // Vision bağlantısı (RobotContainer'da setVision ile verilir)
  private DoubleSupplier mesafe = () -> Double.NaN;
  private BooleanSupplier besleIzni = () -> true;
  private BooleanSupplier devamIzni = () -> true;

  public UpperMechanismSubsystem() {
    // Anahtar: robot merkezi → Hub MERKEZİ (m). 10-31: eski etiket mesafesi + 0,7 ve eski 1.185
    // çarpanı içine katıldı (davranış aynı). Sahada ölçülünce bu satırlar değişecek.
    // 11-01: 2,64 m → 2980 sahada ölçüldü (durarak 5'te 4, 8'de 8). Diğer noktalar sabit açılı atış
    // fiziğinden (uçuş 0,94 s @2,57 m ölçümüyle açı ~67°, hava direnci dahil) bu noktaya oranla.
    // Gece yakın mesafeyi 2280'e indirmiştik: sebep tablo değil eski hazır penceresiydi (yaklaşırken
    // volan hedefin üstündeyken atıyordu). Pencere düzelince fizik değerine döndü.
    rpmTablosu.put(1.4, 2500.0);
    rpmTablosu.put(1.7, 2560.0);
    rpmTablosu.put(2.0, 2690.0);
    rpmTablosu.put(2.3, 2820.0);
    rpmTablosu.put(2.64, 2980.0);
    rpmTablosu.put(3.0, 3150.0);
    rpmTablosu.put(3.7, 3520.0);
    rpmTablosu.put(4.5, 3900.0);

    SmartDashboard.setDefaultNumber("Atis/Hedef RPM", 2500);
    SmartDashboard.setDefaultNumber("Atis/Mesafe m", 2.7);
    SmartDashboard.setDefaultBoolean("Atis/Kalibrasyon modu", false);
    SmartDashboard.setDefaultBoolean("Kol/Testi sifirla", false);

    SparkMaxConfig feederLeftCfg = new SparkMaxConfig();
    feederLeftCfg.idleMode(IdleMode.kBrake).smartCurrentLimit(30);

    SparkMaxConfig feederRightCfg = new SparkMaxConfig();
    feederRightCfg.idleMode(IdleMode.kBrake).smartCurrentLimit(30).follow(feederLeft, true);

    SparkMaxConfig shooterCfg = new SparkMaxConfig();
    shooterCfg.idleMode(IdleMode.kCoast).smartCurrentLimit(40);
    // Hall hız ölçümü: varsayılan 32 ms × 8 ortalama (~100 ms gecikme) çok yavaş. 11-01: 16 ms × 2
    // maçta ±150 rpm titriyordu (REV: periyot 8-64 ms, derinlik 1/2/4/8). 32 ms × 2: titreşim yarı,
    // gecikme ~+24 ms; gerçek titreşimli simde 8 top 3,8 → 2,6 s, sapma da azaldı.
    shooterCfg.encoder.uvwMeasurementPeriod(32).uvwAverageDepth(2);

    SparkMaxConfig shooter2Cfg = new SparkMaxConfig();
    shooter2Cfg.idleMode(IdleMode.kCoast).smartCurrentLimit(40).follow(shooter, true);

    SparkMaxConfig rollerCfg = new SparkMaxConfig();
    rollerCfg.idleMode(IdleMode.kCoast).smartCurrentLimit(30);

    SparkMaxConfig conveyorCfg = new SparkMaxConfig();
    conveyorCfg.idleMode(IdleMode.kBrake).smartCurrentLimit(25);

    // Kol: enkoder değeri kol çıkışının DERECESİ olsun (motor turu * 360 / 80)
    SparkMaxConfig armCfg = new SparkMaxConfig();
    armCfg.idleMode(IdleMode.kBrake).smartCurrentLimit(25);
    armCfg.encoder.positionConversionFactor(360.0 / ARM_REDUKSIYON);

    feederLeft.configure(feederLeftCfg, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    feederRight.configure(feederRightCfg, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    shooter.configure(shooterCfg, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    shooter2.configure(shooter2Cfg, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    roller.configure(rollerCfg, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    conveyor.configure(conveyorCfg, ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    arm.configure(armCfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    arm.getEncoder().setPosition(0); // robot açılırken kol KAPALI (yukarıda) konumda olmalı
  }

  /** Vision'dan mesafe ve "besleme izni" bilgisini bağlar. */
  public void setVision(DoubleSupplier mesafe, BooleanSupplier besleIzni,
      BooleanSupplier devamIzni) {
    this.mesafe = mesafe;
    this.besleIzni = besleIzni;
    this.devamIzni = devamIzni;
  }

  public boolean atisAktifMi() {
    return atisAktif;
  }

  public boolean atisHazirMi() {
    return atisAktif && besleniyor;
  }

  // ---------------- Kol: sadece ilk çağrıda iner ----------------

  /** İlk çağrıda kolu indirmeye başlar, sonraki çağrılar hiçbir şey yapmaz. */
  public void kolAcmayiBaslat() {
    if (kolDurum == KolDurum.KAPALI) {
      kolDurum = KolDurum.ACILIYOR;
      kolHata = false;
      itmeHedefDeg = null;
      kolZaman.restart();
      kolTamamFiltre.calculate(false);
    }
  }

  /**
   * İnce ayar: kolu kol açısı olarak ARM_ITME_DEG kadar oynatır.
   * yon = +1 (D-pad sağ) ya da -1 (D-pad sol). Kol inerken (ACILIYOR) yok sayılır.
   */
  public void kolItele(double yon) {
    if (kolDurum == KolDurum.ACILIYOR || DriverStation.isDisabled()) {
      return;
    }
    double baz = itmeHedefDeg != null ? itmeHedefDeg : arm.getEncoder().getPosition();
    itmeHedefDeg = baz + Math.signum(yon) * ARM_ITME_DEG;
    itmeZaman.restart();
  }

  // ---------------- [DENEY 11-25] Mekanizma keşfi (Ar-Ge) ----------------
  // Tek bir motoru voltajla sür, 50 Hz ölç. PC'deki canli_sunucu deneyleri (kol tarama, yere değme, bastırma,
  // volan karakterizasyonu, alma matrisi) bununla yeniden deploy olmadan yapar. Motor başına güvenlik zarfı:
  // azami voltaj, azami süre (<=3 s, yineleme ile uzar = ölü adam), akım sınırı (tutunca DURUR ve nedeni yazılır),
  // kol için açı aralığı. Disabled olunca her şey durur.
  private String deneyAd = null;
  private SparkMax deneyMotor = null;
  private double deneyVolt = 0;
  private double deneyBitis = 0;
  private double deneyAkimSinir = 0;
  private String deneySonuc = "";
  private int deneySayac = 0;
  private final Debouncer deneyAkimFiltre = new Debouncer(0.08, DebounceType.kRising);

  private SparkMax deneyMotoru(String ad) {
    switch (ad) {
      case "kol": return arm;
      case "roller": return roller;
      case "konveyor": return conveyor;
      case "besleme": return feederLeft;
      case "atici": return shooter;
      default: return null;
    }
  }

  private static double deneyMaxVolt(String ad) {
    return ad.equals("kol") ? edu.wpi.first.wpilibj.Preferences.getDouble("Deney/KolMaxV", 4.0) : 12.0;
  }

  public boolean deneyMotorVar(String ad) {
    return deneyMotoru(ad) != null;
  }

  public boolean deneyAktif(String ad) {
    return ad.equals(deneyAd);
  }

  /** Yeni deney ya da aynı motorun hedefini güncelle (akış: ~10 Hz yinelenir). akimA <= 0 → varsayılan. */
  public String deneyAyarla(String ad, double volt, double sure, double akimA) {
    SparkMax m = deneyMotoru(ad);
    if (m == null) {
      return "RED: motor yok " + ad;
    }
    if (DriverStation.isDisabled()) {
      return "RED: disabled";
    }
    double vmax = deneyMaxVolt(ad);
    deneyVolt = MathUtil.clamp(volt, -vmax, vmax);
    deneyBitis = Timer.getFPGATimestamp() + MathUtil.clamp(sure > 0 ? sure : 0.5, 0.05, 3.0);
    deneyAkimSinir = akimA > 0 ? Math.min(akimA, ad.equals("kol") ? 22 : 60) : (ad.equals("kol") ? 12 : 50);
    if (!ad.equals(deneyAd)) {
      if (deneyMotor != null) {
        deneyMotor.setVoltage(0);
      }
      deneyAd = ad;
      deneyMotor = m;
      deneyAkimFiltre.calculate(false);
      deneySayac++;
    }
    deneySonuc = "SURUYOR " + ad + " " + deneyVolt + " V";
    return deneySonuc;
  }

  public void deneyDur(String neden) {
    if (deneyMotor != null) {
      deneyMotor.setVoltage(0);
    }
    if (deneyAd != null) {
      deneySonuc = "BITTI " + deneyAd + ": " + neden;
      frc.sirius.KaraKutu.olay("DENEY " + deneySonuc);
    }
    deneyAd = null;
    deneyMotor = null;
    deneyVolt = 0;
  }

  /** Kol sayacını sıfırla: yalnız kol kapalı (iç) dayanaktayken çağrılır (Rasi/kamera teyidi). */
  public void kolSayaciSifirla() {
    arm.getEncoder().setPosition(0);
    frc.sirius.KaraKutu.olay("KOL SAYACI SIFIRLANDI");
  }

  /** Deney komutu: alt sistemi tutar (varsayılan bekleme komutu motorlara yazmasın), deney bitince biter. */
  public Command deneyKomutu() {
    return run(() -> { }).until(() -> deneyAd == null).finallyDo(() -> deneyDur("komut bitti/iptal"))
        .withName("Deney");
  }

  private void deneyPeriyodik() {
    if (deneyAd != null) {
      double akim = deneyMotor.getOutputCurrent();
      if (DriverStation.isDisabled()) {
        deneyDur("disabled");
      } else if (Timer.getFPGATimestamp() > deneyBitis) {
        deneyDur("sure doldu");
      } else if (deneyAkimFiltre.calculate(akim > deneyAkimSinir)) {
        deneyDur("AKIM SINIRI " + Math.round(akim) + " A (dayandi/sikisti)");
      } else if (deneyAd.equals("kol")) {
        double d = arm.getEncoder().getPosition() * ARM_YON;          // açılma yönü +
        double dmax = edu.wpi.first.wpilibj.Preferences.getDouble("Deney/KolMaxDeg", 100.0);
        double dmin = edu.wpi.first.wpilibj.Preferences.getDouble("Deney/KolMinDeg", -5.0);
        double v = deneyVolt * ARM_YON;
        if ((d >= dmax && v > 0) || (d <= dmin && v < 0)) {
          deneyDur("KOL ACI SINIRI " + Math.round(d) + " derece");
        } else {
          arm.setVoltage(deneyVolt);
        }
      } else {
        deneyMotor.setVoltage(deneyVolt);
      }
    }
    // 50 Hz ölçüm (deney yokken 10 Hz): konum (kol: derece, diğerleri motor turu), hız (kol: derece/s, diğerleri rpm),
    // uygulanan volt, akım, sıcaklık. PC bunları okuyup deneyleri değerlendirir.
    if (deneyAd != null || (++deneyYayinSira % 5) == 0) {
      deneyYayinla("kol", arm, 60.0);
      deneyYayinla("roller", roller, 1.0);
      deneyYayinla("konveyor", conveyor, 1.0);
      deneyYayinla("besleme", feederLeft, 1.0);
      deneyYayinla("atici", shooter, 1.0);
      SmartDashboard.putString("Deney/Durum", deneySonuc);
      SmartDashboard.putNumber("Deney/Sayac", deneySayac);
      SmartDashboard.putNumber("Deney/Zaman", Timer.getFPGATimestamp());
    }
  }

  private int deneyYayinSira = 0;

  private void deneyYayinla(String ad, SparkMax m, double hizCarpan) {
    // kol: konum derece (positionConversionFactor); hız motor rpm (velocity çevrimi yok) → ×(360/80)/60 = derece/s
    double hiz = m.getEncoder().getVelocity();
    if (ad.equals("kol")) {
      hiz = hiz * (360.0 / ARM_REDUKSIYON) / hizCarpan;
    }
    SmartDashboard.putNumberArray("Deney/" + ad, new double[] {
        m.getEncoder().getPosition(), hiz, m.getAppliedOutput() * m.getBusVoltage(),
        m.getOutputCurrent(), m.getMotorTemperature()});
  }

  @Override
  public void periodic() {
    // Kara kutu: atıcı/besleme motorları (iki atıcı motorunun hızı ayrı: biri kayarsa görünür)
    frc.sirius.KaraKutu.sayi("Atici/RPM ID2", shooter.getEncoder().getVelocity());
    frc.sirius.KaraKutu.sayi("Atici/RPM ID3", shooter2.getEncoder().getVelocity());
    frc.sirius.KaraKutu.sayi("Atici/Akim ID2", shooter.getOutputCurrent());
    frc.sirius.KaraKutu.sayi("Atici/Akim ID3", shooter2.getOutputCurrent());
    frc.sirius.KaraKutu.sayi("Atici/Sicaklik ID2", shooter.getMotorTemperature());
    frc.sirius.KaraKutu.sayi("Atici/Sicaklik ID3", shooter2.getMotorTemperature());
    frc.sirius.KaraKutu.sayi("Atici/Cikis ID2", shooter.getAppliedOutput());
    frc.sirius.KaraKutu.sayi("Besleme/Cikis", feederLeft.getAppliedOutput());
    frc.sirius.KaraKutu.sayi("Besleme/Akim", feederLeft.getOutputCurrent());
    frc.sirius.KaraKutu.sayi("Konveyor/Akim", conveyor.getOutputCurrent());
    frc.sirius.KaraKutu.sayi("Atici/Hata ID2", shooter.getFaults().rawBits);
    frc.sirius.KaraKutu.sayi("Atici/Uyari ID2", shooter.getWarnings().rawBits);
    // Test için: kolu elle kapatıp Shuffleboard'dan bu kutuyu işaretle, kol tekrar açılabilir.
    if (SmartDashboard.getBoolean("Kol/Testi sifirla", false)) {
      SmartDashboard.putBoolean("Kol/Testi sifirla", false);
      arm.set(0);
      arm.getEncoder().setPosition(0);
      kolDurum = KolDurum.KAPALI;
      kolHata = false;
      itmeHedefDeg = null;
    }

    double derece = arm.getEncoder().getPosition();
    if (deneyAktif("kol")) { // [DENEY 11-25] kol deneyde: normal kol denetimi yazmaz
      deneyPeriyodik();
      SmartDashboard.putNumber("Kol/Derece", derece);
      SmartDashboard.putNumber("Kol/Akim A", arm.getOutputCurrent());
      return;
    }
    boolean zorlaniyor = kolZorlanma.calculate(arm.getOutputCurrent() > ARM_ZORLANMA_A);
    if (zorlaniyor && (kolDurum == KolDurum.ACILIYOR || itmeHedefDeg != null)) {
      arm.set(0);
      if (kolDurum == KolDurum.ACILIYOR) {
        kolDurum = KolDurum.ACILDI; // dayandı = ya açıldı ya da zaten açıktı
      }
      itmeHedefDeg = null;
      System.out.println("KOL zorlandı (" + arm.getOutputCurrent() + " A): durduruldu");
    }

    if (kolDurum == KolDurum.ACILIYOR) {
      if (DriverStation.isDisabled()) {
        arm.set(0);
        kolZaman.restart();
      } else {
        double hedef = ARM_YON * ARM_ACMA_DEG;
        double hata = hedef - derece;
        if (kolTamamFiltre.calculate(Math.abs(hata) < ARM_TOLERANS_DEG)) {
          arm.set(0);
          kolDurum = KolDurum.ACILDI;
        } else if (kolZaman.hasElapsed(ARM_ZAMAN_ASIMI_S)) {
          arm.set(0); // hedefe varamadı: motoru zorlama
          kolDurum = KolDurum.ACILDI;
          kolHata = true;
        } else {
          double guc = MathUtil.clamp(ARM_KP * hata, -ARM_MAX_GUC, ARM_MAX_GUC);
          if (Math.abs(guc) < ARM_MIN_GUC) {
            guc = Math.copySign(ARM_MIN_GUC, guc);
          }
          arm.set(guc);
        }
      }
    } else if (itmeHedefDeg != null && !DriverStation.isDisabled()) {
      // İnce ayar hareketi
      double hata = itmeHedefDeg - derece;
      if (Math.abs(hata) < ARM_ITME_TOLERANS_DEG || itmeZaman.hasElapsed(ARM_ITME_ZAMAN_ASIMI_S)) {
        arm.set(0);
        itmeHedefDeg = null;
      } else {
        double guc = MathUtil.clamp(ARM_KP * hata, -ARM_ITME_MAX_GUC, ARM_ITME_MAX_GUC);
        if (Math.abs(guc) < ARM_ITME_MIN_GUC) {
          guc = Math.copySign(ARM_ITME_MIN_GUC, guc);
        }
        arm.set(guc);
      }
    } else {
      itmeHedefDeg = null;
      arm.set(0); // KAPALI ya da ACILDI: motor işlevsiz (brake modunda yerinde durur)
    }

    SmartDashboard.putString("Kol/Durum", kolDurum.name());
    SmartDashboard.putNumber("Kol/Derece", derece);
    SmartDashboard.putBoolean("Kol/Hata", kolHata);
    SmartDashboard.putNumber("Kol/Akim A", arm.getOutputCurrent());
    deneyPeriyodik(); // [DENEY 11-25]
  }

  // ---------------- Komutlar ----------------

  /** LT: içeri alma. Roller ve konveyör birlikte döner, bırakınca durur. */
  public Command intakeCommand() {
    return startEnd(
        () -> {
          roller.set(ROLLER_SPEED);
          conveyor.set(CONVEYOR_INTAKE_SPEED);
        },
        () -> {
          roller.set(0);
          conveyor.set(0);
        });
  }

  /** A: sıkışmayı aç / dışarı at. Roller, konveyör ve besleme ters döner. */
  public Command ejectCommand() {
    return startEnd(
        () -> {
          roller.set(-ROLLER_SPEED);
          conveyor.set(-CONVEYOR_SPEED);
          feederLeft.set(-FEED_SPEED);
        },
        () -> {
          roller.set(0);
          conveyor.set(0);
          feederLeft.set(0);
        });
  }

  /**
   * B tuşu: shooter sabit güçle (B_SHOOTER_GUC) döner. B_BESLEME açıksa kısa bir hızlanma
   * süresinden sonra besleme + konveyör topu iter. Bırakınca hepsi durur.
   */
  public Command shootCommand() {
    return runOnce(bZaman::restart).andThen(run(() -> {
      shooter.set(SHOOTER_DIR * B_SHOOTER_GUC);
      boolean besle = B_BESLEME && bZaman.hasElapsed(B_BESLEME_GECIKME_S);
      feederLeft.set(besle ? FEED_SPEED : 0.0);
      conveyor.set(besle ? CONVEYOR_SPEED : 0.0);
    })).finallyDo(this::stop);
  }

  /**
   * RT / otonom: Limelight mesafesine göre RPM tablosundan atış. Shooter hıza çıkar, hız tamam
   * VE izin varsa besleme + konveyör topu iter. Basılı tutulduğu sürece beslemeye devam eder.
   */
  /** Manuel atışta kullanılan sabit mesafe (NaN = kapalı, kamera mesafesi kullanılır). */
  private double manuelMesafe = Double.NaN;

  /**
   * B: MANUEL atış. Kamera yok: robotu potaya elle çevir, sabit mesafenin (varsayılan 2,64 m =
   * otonom/antrenman noktası) hızına çıkar, hız tamam olunca besler. Hız denetimi RT ile aynı.
   * Mesafe Preferences "Atis/ManuelMesafeM", ATIŞ AYARI (rpm) kutusu burada da geçerli.
   */
  public Command manuelAtisCommand() {
    return edu.wpi.first.wpilibj2.command.Commands.runOnce(() -> {
      frc.sirius.Ayar.ilkDouble("Atis/ManuelMesafeM", 2.64);
      manuelMesafe = edu.wpi.first.wpilibj.Preferences.getDouble("Atis/ManuelMesafeM", 2.64);
      frc.sirius.KaraKutu.olay("MANUEL ATIS " + manuelMesafe + " m");
    }).andThen(shootWhenReadyCommand()).finallyDo(() -> manuelMesafe = Double.NaN);
  }

  public Command shootWhenReadyCommand() {
    return runOnce(() -> {
      besleniyor = false;
      beslemeBekliyor = false;
      shooterI = 0;
      hazirFiltre.calculate(false);
      geriCekSure = GERI_CEK_ILK_S;
      geriCekZaman.restart();
      atisSuresi.restart();
      sonDurusZaman.restart();
      topSayisi = 0;
      topKaydi.setLength(0);
      sonOlculen = 0;
      java.util.Arrays.fill(olcGecmis, 0);
    }).andThen(run(this::atisDongusu)).finallyDo(this::stop);
  }

  private double hedefRpm() {
    // Mesafe: vision'dan; etiket kaybolursa son görülen kısa süre tutulur
    double m = Double.isNaN(manuelMesafe) ? mesafe.getAsDouble() : manuelMesafe;
    double simdi = Timer.getFPGATimestamp();
    if (!Double.isNaN(manuelMesafe)) {
      // manuel: sabit mesafe, hafızaya yazma
    } else if (!Double.isNaN(m)) {
      sonMesafe = m;
      sonMesafeZamani = simdi;
    } else if (simdi - sonMesafeZamani < MESAFE_HAFIZA_S) {
      m = sonMesafe;
    } else {
      m = SmartDashboard.getNumber("Atis/Mesafe m", 2.7); // hiç görülmediyse elle girilen
    }
    SmartDashboard.putNumber("Atis/Kullanilan mesafe", m);

    // Kalibrasyon modunda RPM elle girilir (çarpan uygulanmaz)
    if (SmartDashboard.getBoolean("Atis/Kalibrasyon modu", false)) {
      return SmartDashboard.getNumber("Atis/Hedef RPM", 2500);
    }
    // Sahada ince ayar (kod açmadan): MAÇ sekmesindeki "ATIŞ AYARI (rpm)". Uzun → eksi, kısa → artı.
    double ofset = edu.wpi.first.wpilibj.Preferences.getDouble("Atis/OfsetRpm", 0);
    return Math.min(rpmTablosu.get(m) * RPM_CARPANI + MathUtil.clamp(ofset, -400, 400),
        MAX_HEDEF_RPM);
  }

  /** Volan hız denetimi: büyük açıkta 12 V, yakında ileri besleme + P (+ yavaş I), üstteyse fren. */
  private double hizDenetle(double hedef, double olculen, boolean integralSerbest) {
    double hata = hedef - olculen;
    double volt;
    if (hata > Math.max(BANG_MIN_RPM, BANG_ORAN * hedef)) {
      volt = 12.0; // top sonrası / ilk kalkış: en hızlı toparlan
    } else {
      // I yalnız hedefe yakınken ve top çıkışından sonra bir süre geçince: top düşüşlerinde birikip
      // sonraki topları uzun göndermesin
      if (integralSerbest && Math.abs(hata) < 0.03 * hedef) {
        shooterI = MathUtil.clamp(shooterI + SHOOTER_KI * hata * 0.02, -SHOOTER_I_MAX_V,
            SHOOTER_I_MAX_V);
      }
      volt = SHOOTER_KS + SHOOTER_KV * hedef + shooterI
          + (hata >= 0 ? SHOOTER_KP : SHOOTER_KP_FREN) * hata;
    }
    if (hata < -Math.max(80, 0.04 * hedef)) {
      volt = -4.0; // çok hızlı (hedef düştü): ters voltajla fren
    }
    volt = MathUtil.clamp(volt, -4.0, 12.0);
    shooter.setVoltage(SHOOTER_DIR * volt);
    return volt;
  }

  private double shooterRpm() {
    return Math.abs(shooter.getEncoder().getVelocity());
  }

  private void atisDongusu() {
    atisAktif = true;
    double hedef = hedefRpm();
    double olculen = shooterRpm();
    double hata = hedef - olculen; // + = yavaş
    // 11-01 maç kaydı: tek ölçüm ±150 rpm titriyor (hall sensörü, 16 ms pencere), hazır penceresinde
    // ancak %35 kalıyordu → besleme sürekli duruyordu (otonomda 16 s'de 1 s besleme). Hazır/bant
    // kararı son 4 ölçümün ortalamasıyla (≈60 ms): titreşim yarıya iner.
    hazirGecmis[hazirSira++ % 4] = olculen;
    double olcOrt = hazirSira < 4 ? olculen
        : (hazirGecmis[0] + hazirGecmis[1] + hazirGecmis[2] + hazirGecmis[3]) / 4.0;
    double hataOrt = hedef - olcOrt;
    double volt = hizDenetle(hedef, olculen,
        !beslemeBekliyor && sonDurusZaman.hasElapsed(0.3));

    // Hazır penceresi: altı biraz geniş, üstü dar (hızlı çıkan top uzun gider)
    double alt = Math.max(HAZIR_ALT_MIN, HAZIR_ALT_ORAN * hedef);
    double ust = Math.max(HAZIR_UST_MIN, HAZIR_UST_ORAN * hedef);
    // Akü zayıf ve hedef çok yüksekse (≥4300 rpm, 12 V'a dayanır) alt pencere genişler
    if (hedef >= 4300 && atisSuresi.hasElapsed(1.5)) {
      alt = Math.max(alt, 0.06 * hedef);
    }
    boolean hizTamam = hazirFiltre.calculate(hataOrt <= alt && hataOrt >= -ust);
    boolean izin = !Double.isNaN(manuelMesafe) || besleIzni.getAsBoolean();
    // Beslerken: hız bandın dışına çıktı (top çıktı / volan geride) ya da nişan/ivme bozuldu → bekle
    boolean disarida = hataOrt > Math.max(60, DUR_ALT_ORAN * hedef)
        || hataOrt < -Math.max(45, DUR_UST_ORAN * hedef);
    boolean devam = !Double.isNaN(manuelMesafe) || devamIzni.getAsBoolean();

    if (!besleniyor) {
      if (hizTamam && izin) {
        besleniyor = true;
        beslemeBekliyor = false;
        System.out.println(String.format("KALIBRASYON rpmTablosu.put(%.2f, %.0f);",
            SmartDashboard.getNumber("Atis/Kullanilan mesafe", -1), hedef));
      }
    } else if (!beslemeBekliyor) {
      if (disarida || !devam) {
        // Sıradaki topu tut: yalnız dur. 11-01 pit: her topta geri çevirmek besleyici/konveyörde
        // takırtı yaptı (ileri-geri-ileri yön değişimi), o yüzden top arası geri çekme yok.
        beslemeBekliyor = true;
        geriCekSure = 0;
        geriCekZaman.restart();
        sonDurusZaman.restart();
      }
    } else if (hizTamam && izin) {
      beslemeBekliyor = false;
    }

    // Top kaydı: beslerken hızda ani düşüş = bir top çıktı. Düşüşten önceki hız = topun çıkış hızı.
    // Eşik: ölçüm 44,6 rpm'lik basamaklarla titriyor (Q15'te 2-3 basamak = sahte top). Gerçek top
    // düşüşü ~%7, o yüzden en az %4 ve 3 basamak.
    if (besleniyor && sonOlculen > 0 && sonOlculen - olculen > Math.max(0.04 * hedef, 134)
        && sonOlculen >= hedef - alt) {
      topSayisi++;
      if (topKaydi.length() > 400) {
        topKaydi.setLength(0);
      }
      topKaydi.append(String.format("%d:%.2fm h%.0f c%.0f(%+.1f%%) ", topSayisi,
          SmartDashboard.getNumber("Atis/Kullanilan mesafe", -1), hedef, sonOlculen,
          100.0 * (sonOlculen - hedef) / hedef));
      SmartDashboard.putString("Atis/Top kaydi", topKaydi.toString());
      frc.sirius.KaraKutu.olay(String.format("TOP %d mesafe %.2f hedef %.0f cikis %.0f (%+.1f%%)",
          topSayisi, SmartDashboard.getNumber("Atis/Kullanilan mesafe", -1), hedef, sonOlculen,
          100.0 * (sonOlculen - hedef) / hedef));
      SmartDashboard.putNumber("Atis/Top sayisi", topSayisi);
      java.util.Arrays.fill(olcGecmis, olculen);
    }
    olcGecmis[olcSira++ % 3] = olculen;
    sonOlculen = Math.max(olcGecmis[0], Math.max(olcGecmis[1], olcGecmis[2]));

    boolean geriCek = !geriCekZaman.hasElapsed(geriCekSure) && (!besleniyor || beslemeBekliyor);
    boolean besle = besleniyor && !beslemeBekliyor && !beslemeKapali;
    if (geriCek && !beslemeKapali) {
      feederLeft.set(-Math.signum(FEED_SPEED) * GERI_CEK_HIZ); // ters: top atıcıdan uzaklaşır
      conveyor.set(0.0);
    } else {
      feederLeft.set(besle ? FEED_SPEED : 0.0);
      conveyor.set(besle ? CONVEYOR_SPEED : 0.0);
    }

    SmartDashboard.putNumber("Atis/Hedef (kullanilan) RPM", hedef);
    SmartDashboard.putNumber("Atis/Olculen RPM", olculen);
    SmartDashboard.putNumber("Atis/Volt", volt);
    SmartDashboard.putBoolean("Atis/Hiz tamam", hizTamam);
    SmartDashboard.putBoolean("Atis/Hizalama izni", izin);
    SmartDashboard.putBoolean("Atis/Hazir", besle);
  }

  /** Kuru deneme: true iken atış komutları besleme yapmaz (top atılmaz). */
  public void setKuru(boolean kuru) {
    beslemeKapali = kuru;
  }

  /** Test: atıcıyı verilen RPM'de döndürür, BESLEMEZ (top atılmaz). Hız kontrolünü ölçmek için. */
  public Command atisHizTestCommand(double rpm) {
    return runOnce(() -> {
      SmartDashboard.putBoolean("Atis/Kalibrasyon modu", true);
      SmartDashboard.putNumber("Atis/Hedef RPM", rpm);
      beslemeKapali = true;
      besleniyor = false;
      beslemeBekliyor = false;
      shooterI = 0;
      hazirFiltre.calculate(false);
    }).andThen(run(this::atisDongusu)).finallyDo(() -> {
      beslemeKapali = false;
      stop();
    });
  }

  /**
   * Varsayılan: maçta (teleop/otonom enabled) atıcı hafifçe döner, RT'ye basınca hızlı hazır olur.
   * Robot disabled iken hiç dönmez. Preferences "Atis/BeklemeRPM" (0 = kapalı).
   */
  public Command beklemeCommand() {
    edu.wpi.first.wpilibj.Preferences.initDouble("Atis/BeklemeRPM", 1500);
    return run(() -> {
      double r = DriverStation.isEnabled()
          ? edu.wpi.first.wpilibj.Preferences.getDouble("Atis/BeklemeRPM", 1500) : 0;
      shooter.setVoltage(r > 0 ? SHOOTER_DIR * (SHOOTER_KS + SHOOTER_KV * r) : 0);
      feederLeft.set(0);
      conveyor.set(0);
      roller.set(0);
    }).withName("Bekleme");
  }

  /** Atıcıyı önceden hızlandırır (otonomda sürerken), beslemez. */
  public Command spinUpCommand() {
    return runOnce(() -> shooterI = 0).andThen(run(() -> {
      hizDenetle(hedefRpm(), shooterRpm(), true);
      feederLeft.set(0);
      conveyor.set(0);
    }));
  }

  /** Kol hariç her şeyi durdurur (kol periodic ile yönetilir). */
  public void stop() {
    atisAktif = false;
    besleniyor = false;
    feederLeft.set(0);
    shooter.set(0);
    roller.set(0);
    conveyor.set(0);
  }
}