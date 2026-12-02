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
import edu.wpi.first.wpilibj2.command.Commands;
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
  private static final double ROLLER_SPEED = 0.8; // 11-26 Rasi: 1.0 çok hızlı, 0.6 az geldi → 0.8
  private static final double CONVEYOR_SPEED = 0.75;         // topu besleme kısmına iter (atış)
  private static final double CONVEYOR_INTAKE_SPEED = 0.75;  // LT ile alırken konveyör hızı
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
  private static final double ARM_ACMA_DEG = 80.0;     // 11-26 Rasi: tam açık = 80 derece (açılışta 0 = kapalı)
  // 11-27 Rasi "kol tam açılmadı": sayaç 87° gösterirken kol yere inmemişti (dişli oranı/sayaç derecesi gerçek
  // açıyla birebir değil). Tam açık artık Preferences "Kol/AcikDeg" (panodan, deploy gerekmez, varsayılan 110).
  // Kol yere değince akım yükselip hız düşer → zorlanma koruması orada durdurur (ACILDI), yere bastırmaz.
  private static double acikDeg() {
    edu.wpi.first.wpilibj.Preferences.initDouble("Kol/AcikDeg", 110.0);
    return MathUtil.clamp(edu.wpi.first.wpilibj.Preferences.getDouble("Kol/AcikDeg", 110.0), 30.0, 175.0);
  }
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
  // 11-26 Rasi "aşağı kadar açılmıyor, en üste kapanmıyor": normal hareket akımı 20 A sınırına dayanıyordu
  // (Kol/Tepe Akim 19,9 A), yalnız akıma bakan koruma kolu yolun ortasında "zorlandı" diye durduruyordu.
  // Zorlanma artık = yüksek akım VE kol neredeyse duruyor; harekete kalkışın ilk anı (ani akım) sayılmaz.
  private static final double ARM_ZORLANMA_RPM = 150;     // motor devri; 80:1 ile kol ~11 derece/sn
  private static final double ARM_KALKIS_S = 0.3;

  // ---------------- Kol ince ayar: D-pad sağ (+) / sol (-) ----------------
  private static final double ARM_ITME_DEG = 20.0;        // 11-26 Rasi: D-pad sol/sağ 20 derece         // her basışta kol açısı değişimi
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
  private boolean hizTamamSon = false; // 11-26 sürücü göstergesi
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
  // 11-26: ACILIYOR = kol kolHedefDeg'e gidiyor (açma ya da kapama, D-pad aşağı/yukarı)
  private double kolHedefDeg = ARM_YON * ARM_ACMA_DEG;
  private boolean kolHata = false;
  private final Timer kolZaman = new Timer();
  private final Debouncer kolTamamFiltre = new Debouncer(0.2, DebounceType.kRising);
  private final Debouncer kolZorlanma = new Debouncer(ARM_ZORLANMA_S, DebounceType.kRising);

  // Kol ince ayar hedefi (null = ince ayar yok)
  private Double itmeHedefDeg = null;
  // 11-26: highest arm current while enabled (measure normal motion before lowering the limits)
  private double kolTepeAkim = 0.0;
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
    // 11-27 video ölçümü (ATIŞ AYARI +280 ile): 2,9 m 6/6 (5 girdi, 1 konveyörde), 2,0 m 5/6 (1 uzun) →
    // yakın uçta 60 rpm eksi. 2,64 m ve üstü değişmedi.
    rpmTablosu.put(1.4, 2440.0);
    rpmTablosu.put(1.7, 2500.0);
    rpmTablosu.put(2.0, 2630.0);
    rpmTablosu.put(2.3, 2820.0);
    rpmTablosu.put(2.64, 2980.0);
    rpmTablosu.put(3.0, 3190.0); // 11-27: 3,65 m'de toplar 'çok yakın düştü' (Rasi) → uzak uç artırıldı, SINANMADI
    rpmTablosu.put(3.7, 3670.0);
    rpmTablosu.put(4.5, 4100.0);

    SmartDashboard.setDefaultNumber("Atis/Hedef RPM", 2500);
    edu.wpi.first.wpilibj.Preferences.initDouble("Atis/YukV", 0.0);      // [GELISTIRME 11-27] simde fayda yok, 1 V boşta ~40 rpm aşım → varsayılan 0
    edu.wpi.first.wpilibj.Preferences.initBoolean("Atis/TekTek", false);
    edu.wpi.first.wpilibj.Preferences.initBoolean("Atis/OrtancaSuzgec", true); // [GELISTIRME] B: ortanca süzgeç + geniş fren
    edu.wpi.first.wpilibj.Preferences.initBoolean("Atis/KapiDebounce", true);
    edu.wpi.first.wpilibj.Preferences.initBoolean("Intake/OtoYardim", false); // [GELISTIRME 11-27] kapalı: top dedektörü maç kayıtlarında 60 ms'de bir sahte top sayıyor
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
    // 11-26: 25 -> 20 A. 80:1 gearing: 25 A on a NEO is ~36 Nm at the arm, enough to bend it before
    // the software stop (ARM_ZORLANMA_A) reacts. Lower further once Kol/Tepe Akim A shows normal motion current.
    armCfg.idleMode(IdleMode.kBrake).smartCurrentLimit(25); // 11-26: 20 A kolu kaldırmaya yetmiyordu; durma koruması hıza bakıyor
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

  /** Atıcı hedef hıza oturdu mu (yalnız atış aktifken anlamlı). */
  public boolean hizTamamMi() {
    return atisAktif && hizTamamSon;
  }

  public int getTopSayisi() {
    return topSayisi;
  }

  public String getKolDurum() {
    return kolDurum.name() + (kolHata ? " (HATA)" : "");
  }

  public boolean atisHazirMi() {
    return atisAktif && besleniyor;
  }

  // ---------------- Kol: sadece ilk çağrıda iner ----------------

  /** Kolu tam açar (D-pad aşağı). 11-26: her durumdan çalışır (eskiden yalnız ilk basışta). */
  public void kolAcmayiBaslat() {
    // 11-27 Rasi: "kol bumpera baskı yapsın, akım sınırlayıcı kessin, orada kalsın, orası en aşağısı sayılsın".
    // Hedef bilinen açığın 25° ötesi: kol tampona dayanınca zorlanma koruması durdurur ve o açı Kol/AcikDeg
    // olarak kaydedilir (bir sonraki açılış ve ince ayar sınırı orası).
    // 11-29 Rasi: "5 derece daha az açılsın, bumpera fazla biniyor": hedef artık bilinen açığın 5° gerisi (tampona
    // bastırmaz, konum denetimiyle durur). Fark panodan: Kol/AcmaFarkDeg (- = daha az açılır, + = tampona bastırır).
    kolHedefeGit(ARM_YON * MathUtil.clamp(acikDeg() + pref("Kol/AcmaFark2", 6.0), 30.0, 175.0));
  }

  /** Kolu tam kapatır (D-pad yukarı). Kapalı dayanağa dayanırsa sayaç orada 0'lanır. */
  public void kolKapat() {
    kolHedefeGit(0.0);
  }

  private void kolHedefeGit(double hedefDeg) {
    if (DriverStation.isDisabled()) {
      return;
    }
    kolHedefDeg = hedefDeg;
    kolDurum = KolDurum.ACILIYOR;
    kolHata = false;
    itmeHedefDeg = null;
    kolZaman.restart();
    kolTamamFiltre.calculate(false);
  }

  /**
   * İnce ayar: kolu kol açısı olarak ARM_ITME_DEG kadar oynatır.
   * yon = +1 (D-pad sağ) ya da -1 (D-pad sol). Kol inerken (ACILIYOR) yok sayılır.
   */
  public void kolItele(double yon) {
    if (DriverStation.isDisabled()) {
      return;
    }
    // 11-29 Rasi: sol/sag hicbir durumda engellenmesin; acilirken basilirsa acilmayi birakip elle devral
    if (kolDurum == KolDurum.ACILIYOR) {
      kolDurum = KolDurum.ACILDI;
      itmeHedefDeg = null;
    }
    kolTutDeg = Double.NaN; // tutma yeni aciyi yakalasin
    double baz = itmeHedefDeg != null ? itmeHedefDeg : arm.getEncoder().getPosition();
    // 11-26 Rasi: çarpışma olmasın, hedef her zaman 0 (kapalı) ile ARM_ACMA_DEG (açık) arasında kalır
    double hedef = (baz * ARM_YON + Math.signum(yon) * ARM_ITME_DEG);
    itmeHedefDeg = ARM_YON * MathUtil.clamp(hedef, 0.0, 175.0); // 11-29: kayitli aciyla sinirlanmasin
    if (hedef > 60.0) kolDurum = KolDurum.ACILDI; // asagida tutma devrede kalsin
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

  // 11-26 Rasi: robot disable iken kol fren modunda olmasın, elle kaldırılabilsin. Enable olunca fren geri gelir.
  // Yalnız durum değişince yazılır (kalıcı değil, SPARK açılışta brake konfigürasyonuyla başlar).
  private Boolean kolFrenli = null;

  private void kolFrenGuncelle() {
    boolean fren = !DriverStation.isDisabled();
    if (kolFrenli != null && kolFrenli == fren) {
      return;
    }
    // 11-27: yalnız kol kapalıya yakınsa (sayaç <30°) sıfırla. Disable'da elle oynatılan kolu sayaç zaten izliyor
    // (fren kapalı ama enkoder sayıyor); kol açıkken enable edilince sıfırlamak açıyı bozardı.
    if (fren && kolFrenli != null && Math.abs(arm.getEncoder().getPosition()) < 30.0) {
      // 11-26 Rasi: "enable edişte kolun 0'ını alsın". Disable'da kol elle en üste kaldırılır (fren kapalı),
      // enable anında orası 0 = kapalı sayılır. Kol enable edilirken AÇIKSA sıfır yanlış olur: önce kapatın.
      arm.getEncoder().setPosition(0);
      kolDurum = KolDurum.KAPALI;
      itmeHedefDeg = null;
      frc.sirius.KaraKutu.olay("KOL enable: sayaç 0'landı");
    }
    kolFrenli = fren;
    SparkMaxConfig c = new SparkMaxConfig();
    c.idleMode(fren ? IdleMode.kBrake : IdleMode.kCoast);
    arm.configure(c, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    SmartDashboard.putBoolean("Kol/Fren", fren);
  }

  @Override
  public void periodic() {
    kolFrenGuncelle();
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
    double kolAkim = arm.getOutputCurrent();
    if (!DriverStation.isDisabled()) {
      kolTepeAkim = Math.max(kolTepeAkim, kolAkim);
    }
    // 11-29: açarken ilk 40° (kol üstten ölü noktayı aşarken yavaş ve yüklü) zorlanma sayılmaz; kol 14°'de
    // "zorlandı" deyip yukarıda kalıyordu. Burada motoru 25 A akım sınırı ve 3 sn zaman aşımı korur.
    boolean acilisBasi = kolDurum == KolDurum.ACILIYOR && kolHedefDeg != 0.0 && derece * ARM_YON < 40.0
        && !kolZaman.hasElapsed(1.0); // 1 sn ölü noktayı aşmaya yeter; sayaç yanlışsa tampona 3 sn bastırmasın
    boolean kalkista = acilisBasi || (kolDurum == KolDurum.ACILIYOR && !kolZaman.hasElapsed(ARM_KALKIS_S))
        || (itmeHedefDeg != null && !itmeZaman.hasElapsed(ARM_KALKIS_S));
    boolean zorlaniyor = kolZorlanma.calculate(kolAkim > ARM_ZORLANMA_A
        && Math.abs(arm.getEncoder().getVelocity()) < ARM_ZORLANMA_RPM && !kalkista);
    if (zorlaniyor && (kolDurum == KolDurum.ACILIYOR || itmeHedefDeg != null)) {
      // 11-26: stalled while CLOSING (fine adjust toward the closed end) = arm is on the closed hard stop.
      // Use it like a limit switch: that point is 0 degrees again (fixes a wrong zero after a code restart).
      boolean kapatirken = ((kolDurum == KolDurum.ACILIYOR && kolHedefDeg == 0.0)
              || (kolDurum != KolDurum.ACILIYOR && itmeHedefDeg != null
                  && (itmeHedefDeg - derece) * ARM_YON < 0))
          && derece * ARM_YON < 30.0; // an obstacle mid-travel (arm correctly zeroed, far open) is not the stop
      arm.set(0);
      if (kapatirken) {
        arm.getEncoder().setPosition(0);
        kolDurum = KolDurum.KAPALI;
        frc.sirius.KaraKutu.olay("KOL kapalı dayanakta: sayaç sıfırlandı (" + kolAkim + " A)");
      }
      // 11-29: açık açı artık yalnız elle (Kol/AcikDeg); tampona dayanınca kaydetmek açıyı maç maç kaydırıyordu.
      if (false && kolDurum == KolDurum.ACILIYOR && kolHedefDeg != 0.0 && derece * ARM_YON > 60.0 && !pompaKalkis) {
        edu.wpi.first.wpilibj.Preferences.setDouble("Kol/AcikDeg", derece * ARM_YON);
        frc.sirius.KaraKutu.olay("KOL tampona dayandı: açık = " + String.format("%.1f", derece) + " derece");
      }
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
        double hedef = kolHedefDeg;
        double hata = hedef - derece;
        if (kolTamamFiltre.calculate(Math.abs(hata) < ARM_TOLERANS_DEG)) {
          arm.set(0);
          kolDurum = hedef == 0.0 ? KolDurum.KAPALI : KolDurum.ACILDI;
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
      // 11-29 Rasi: "top gelince kol yukarı oynuyor, sürekli aşağı basmalı". Açıkken (yerde) hafif sürekli aşağı
      // güç: top kolu kaldıramaz. Güç panodan Kol/TutGuc (0 = eski davranış, brake ile serbest bekleme).
      // Düşük görev oranında NEO tamponda dururken ~5 A çeker; 25 A sınırın çok altında, ısınma yok.
      boolean acikTut = kolDurum == KolDurum.ACILDI && !DriverStation.isDisabled() && derece * ARM_YON > 60.0;
      // 11-29 Rasi: "zincir patlayacak gibi tutuyor, akım sınırlı yap". Tampona sürekli bastırmak yerine kolu
      // vardığı açıda TUTAR: yalnız top kolu yukarı ittiğinde (açıdan sapma kadar) geri basar, yerindeyse 0 güç
      // (brake). Akım Kol/TutMaxA'yı aşarsa güç sıfırlanır: zincire binen kuvvet sınırlı.
      if (acikTut && Double.isNaN(kolTutDeg)) {
        kolTutDeg = derece * ARM_YON;
      }
      if (!acikTut) {
        kolTutDeg = Double.NaN;
      }
      double tutGuc = 0.0;
      if (acikTut) {
        double sapma = kolTutDeg - derece * ARM_YON; // + = kol yukarı itildi
        // 11-29 Rasi: "az sıkışsın, orada sabit tutsun": sabit küçük baskı (Kol/BaskiGuc) + itilirse geri basma.
        double baski = MathUtil.clamp(pref("Kol/BaskiGuc2", 0.05), 0.0, 0.20);
        tutGuc = MathUtil.clamp(baski + 0.03 * sapma, 0.0, MathUtil.clamp(pref("Kol/TutGuc2", 0.08), 0.0, 0.25));
        // 11-29 Rasi: "elle yukarı kalkıyor". Akım sınırı aşılınca gücü SIFIRLAMAK kolu serbest bırakıyordu (tam
        // itildiği anda). Artık güç sınıra oranla kısılır: kol sınır akımında (zincire sabit, sınırlı kuvvet) tutar.
        double sinirA = pref("Kol/TutMaxA2", 10.0);
        if (kolAkim > sinirA) {
          tutGuc *= sinirA / kolAkim;
        }
      }
      arm.set(ARM_YON * tutGuc);
    }

    SmartDashboard.putString("Kol/Durum", kolDurum.name());
    SmartDashboard.putNumber("Kol/Derece", derece);
    SmartDashboard.putBoolean("Kol/Hata", kolHata);
    SmartDashboard.putNumber("Kol/Akim A", kolAkim);
    SmartDashboard.putNumber("Kol/Tepe Akim A", kolTepeAkim);
    frc.sirius.KaraKutu.sayi("Kol/Akim", kolAkim);
    deneyPeriyodik(); // [DENEY 11-25]
  }

  // ---------------- Komutlar ----------------

  /** LT: içeri alma. Roller ve konveyör birlikte döner, bırakınca durur. */
  // ---------------- [GELISTIRME 11-27] Akıllı alma ----------------
  // Rasi: "intake alırken bazen konveyöre atamıyor; intake'i kapatıp konveyöre gelmesini sağlamak".
  // Takılma = roller akımı Intake/TakilmaA üstünde Intake/TakilmaS boyunca (top roller ile konveyör arasında
  // sıkışmış, roller dönemiyor). O zaman kol Intake/KaldirDeg kadar kalkar (topu konveyöre bastırır), konveyör
  // tam hızda döner, Intake/YardimS sonra kol eski açısına iner. Bırakınca konveyör Intake/SonrakiS daha döner
  // (yarı yolda kalan top içeri girsin). Akımlar panoda ve kara kutuda: eşikler ilk denemede ayarlanır.
  private final Debouncer takilmaFiltre = new Debouncer(0.25, DebounceType.kRising);
  private final Timer yardimZaman = new Timer();
  private boolean yardimda = false;
  private double yardimOncekiAci = Double.NaN;
  private int takilmaSayisi = 0;

  private static double pref(String ad, double v) {
    edu.wpi.first.wpilibj.Preferences.initDouble(ad, v);
    return edu.wpi.first.wpilibj.Preferences.getDouble(ad, v);
  }

  private void almaDongusu() {
    double ra = roller.getOutputCurrent();
    double ka = conveyor.getOutputCurrent();
    SmartDashboard.putNumber("Intake/Roller A", ra);
    SmartDashboard.putNumber("Intake/Konveyor A", ka);
    frc.sirius.KaraKutu.sayi("Intake/RollerA", ra);
    frc.sirius.KaraKutu.sayi("Intake/KonveyorA", ka);
    boolean oto = edu.wpi.first.wpilibj.Preferences.getBoolean("Intake/OtoYardim", false);
    boolean takildi = takilmaFiltre.calculate(ra > pref("Intake/TakilmaA", 22.0));
    if (oto && !yardimda && takildi && kolDurum == KolDurum.ACILDI) {
      yardimda = true;
      takilmaSayisi++;
      yardimZaman.restart();
      yardimOncekiAci = arm.getEncoder().getPosition();
      itmeHedefDeg = ARM_YON * Math.max(0.0, yardimOncekiAci * ARM_YON - pref("Intake/KaldirDeg", 25.0));
      itmeZaman.restart();
      SmartDashboard.putNumber("Intake/Takilma sayisi", takilmaSayisi);
      frc.sirius.KaraKutu.olay("ALMA takildi (" + String.format("%.1f", ra) + " A): kol yardimi");
    }
    if (yardimda && yardimZaman.hasElapsed(pref("Intake/YardimS", 0.5))) {
      yardimda = false;
      if (!Double.isNaN(yardimOncekiAci)) {
        itmeHedefDeg = yardimOncekiAci;
        itmeZaman.restart();
      }
      takilmaFiltre.calculate(false);
    }
    roller.set(yardimda ? 0.0 : ROLLER_SPEED);   // yardımda roller durur (topu geri itmesin)
    conveyor.set(yardimda ? CONVEYOR_SPEED : CONVEYOR_INTAKE_SPEED);
  }

  public Command intakeCommand() {
    return run(this::almaDongusu)
        .beforeStarting(() -> {
          yardimda = false;
          takilmaFiltre.calculate(false);
        })
        .finallyDo(() -> {
          roller.set(0);
          if (yardimda && !Double.isNaN(yardimOncekiAci)) {
            itmeHedefDeg = yardimOncekiAci; // yardım yarıda kaldıysa kolu geri indir
            itmeZaman.restart();
          }
          yardimda = false;
          konveyorUzatBitis = Timer.getFPGATimestamp() + pref("Intake/SonrakiS", 0.0);
        });
  }

  // ---------------- [11-27 Rasi] Y: kol pompası ----------------
  // Kol yerdeyken Y: kol tam yukarı kalkar ve geri tam iner (tampona), bu sırada roller + konveyör içeri alır.
  // Intake'te kalan toplar konveyöre düşer. Kalkışta zorlanırsa (top sıkıştı) Kol/AcikDeg KAYDEDİLMEZ.
  private boolean pompaKalkis = false;
  private double kolTutDeg = Double.NaN; // açıkken tutulan açı (kol bu açıya geldiğinde kaydedilir)

  /** Kol açık (yerde) mı: Y tuşu buna göre pompa ya da nişan yapar. */
  public boolean kolAcikMi() {
    return kolDurum == KolDurum.ACILDI && arm.getEncoder().getPosition() * ARM_YON > 60.0;
  }

  public Command kolPompaCommand() {
    return Commands.deadline(
            Commands.sequence(
                Commands.runOnce(() -> {
                  pompaKalkis = true;
                  kolHedefeGit(0.0); // 11-27 Rasi: bir kere TAM yukarı (kapalı), sonra tam aşağı
                }),
                Commands.waitUntil(() -> kolDurum != KolDurum.ACILIYOR).withTimeout(2.5),
                Commands.runOnce(() -> {
                  pompaKalkis = false;
                  kolAcmayiBaslat();
                }),
                Commands.waitUntil(() -> kolDurum != KolDurum.ACILIYOR).withTimeout(2.5),
                Commands.waitSeconds(0.3)),
            run(() -> {
              roller.set(ROLLER_SPEED);
              conveyor.set(CONVEYOR_INTAKE_SPEED);
            }))
        .finallyDo(() -> {
          if (pompaKalkis) { // yarıda kesildi (disable): kol yukarıda kalmasın
            pompaKalkis = false;
            kolAcmayiBaslat();
          }
          roller.set(0);
          konveyorUzatBitis = Timer.getFPGATimestamp() + 0.5;
        })
        .withName("Kol pompa");
  }

  private double konveyorUzatBitis = 0; // LT bırakılınca konveyör bu ana kadar döner (bekleme komutunda)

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
      // [GELISTIRME 11-27] Top yükü ileri beslemesi: besleme açıkken top volana değdiği anda tork ister;
      // devir düştükten sonra P ile kovalamak yerine baştan ek voltaj. (Rasi: 3 top girince volan yavaşlıyor.)
      if (beslemeAcikOnceki) {
        volt += edu.wpi.first.wpilibj.Preferences.getDouble("Atis/YukV", 0.0);
      }
    }
    // [GELISTIRME 11-27] Maç kara kutusu (Q19): tek ölçüm ±300 rpm titriyor; ±80 rpm fren eşiği gürültüyle her
    // 20 ms'de 12 V ↔ -4 V geçişi yapıyordu (akım 0↔40 A). Fren yalnız süzülmüş ölçüm %5'ten fazla üstteyse.
    if (edu.wpi.first.wpilibj.Preferences.getBoolean("Atis/OrtancaSuzgec", true) ? hata < -Math.max(150, 0.05 * hedef)
        : hata < -Math.max(80, 0.04 * hedef)) {
      volt = -4.0; // çok hızlı (hedef düştü): ters voltajla fren
    }
    volt = MathUtil.clamp(volt, -4.0, 12.0);
    shooter.setVoltage(SHOOTER_DIR * volt);
    return volt;
  }

  private final Debouncer disaridaFiltre = new Debouncer(0.04, DebounceType.kRising);
  private boolean beslemeAcikOnceki = false;
  private final double[] medGecmis = new double[3];
  private int medSira = 0;

  private static double ortanca3(double a, double b, double c) {
    return Math.max(Math.min(a, b), Math.min(Math.max(a, b), c));
  } // [GELISTIRME 11-27] önceki döngüde besleme açık mıydı

  private double shooterRpm() {
    return Math.abs(shooter.getEncoder().getVelocity());
  }

  private void atisDongusu() {
    atisAktif = true;
    double hedef = hedefRpm();
    // [GELISTIRME 11-27] Denetim ve top tespiti 3 ölçümün ORTANCASI ile (tek örnek sıçramalarını atar, ~20 ms
    // gecikme). Ham ölçüm yalnız kayıt için.
    double ham = shooterRpm();
    medGecmis[medSira++ % 3] = ham;
    double olculen = (medSira < 3 || !edu.wpi.first.wpilibj.Preferences.getBoolean("Atis/OrtancaSuzgec", true)) ? ham
        : ortanca3(medGecmis[0], medGecmis[1], medGecmis[2]);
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
    hizTamamSon = hizTamam;
    boolean izin = !Double.isNaN(manuelMesafe) || besleIzni.getAsBoolean();
    // Beslerken: hız bandın dışına çıktı (top çıktı / volan geride) ya da nişan/ivme bozuldu → bekle
    // [GELISTIRME 11-27] Tek ölçümlük sıçrama beslemeyi kesmesin (6328: kapıda 0,1 s debounce). 40 ms = 2 döngü:
    // gerçek düşüş (top çıkışı) zaten tek tek atış kuralıyla ayrıca yakalanıyor.
    boolean disaridaHam = hataOrt > Math.max(60, DUR_ALT_ORAN * hedef)
        || hataOrt < -Math.max(45, DUR_UST_ORAN * hedef);
    boolean disaridaSuz = disaridaFiltre.calculate(hataOrt > Math.max(60, DUR_ALT_ORAN * hedef)
        || hataOrt < -Math.max(45, DUR_UST_ORAN * hedef));
    boolean disarida = edu.wpi.first.wpilibj.Preferences.getBoolean("Atis/KapiDebounce", true) ? disaridaSuz : disaridaHam;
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
    // top tespiti robottaki gibi HAM ölçümle (yeni eşik kayıtlarla doğrulanamadı: gerçek top sayısı bilinmiyor)
    if (besleniyor && sonOlculen > 0 && sonOlculen - ham > Math.max(0.04 * hedef, 134)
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
      java.util.Arrays.fill(olcGecmis, ham);
      // [GELISTIRME 11-27] Tek tek atış: her top çıkınca sıradaki top, volan hazır penceresine dönene kadar
      // bekler. Böylece 2.-3. top yavaşlamış volandan çıkmaz, her top aynı devirde gider (menzil farkı yok).
      if (edu.wpi.first.wpilibj.Preferences.getBoolean("Atis/TekTek", false)) {
        beslemeBekliyor = true;
        sonDurusZaman.restart();
      }
    }
    olcGecmis[olcSira++ % 3] = ham;
    sonOlculen = Math.max(olcGecmis[0], Math.max(olcGecmis[1], olcGecmis[2]));

    boolean geriCek = !geriCekZaman.hasElapsed(geriCekSure) && (!besleniyor || beslemeBekliyor);
    boolean besle = besleniyor && !beslemeBekliyor && !beslemeKapali;
    beslemeAcikOnceki = besle;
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
      conveyor.set(Timer.getFPGATimestamp() < konveyorUzatBitis ? CONVEYOR_INTAKE_SPEED : 0); // [GELISTIRME]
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
