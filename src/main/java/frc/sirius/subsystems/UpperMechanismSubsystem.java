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
  private static final double SHOOTER_KP = 0.003;             // V / rpm
  private static final double SHOOTER_KI = 0.004;             // V / (rpm·s)
  private static final double SHOOTER_I_MAX_V = 3.0;
  private static final double BANG_ESIK_RPM = 400; // 10-31: 250'de +109 rpm aşım            // bu kadar düşükse 12 V ile toparlan
  // Hazır: hedefin ±%3'ü (en az 50 rpm). Beslerken %6'dan fazla düşerse besleme bekler.
  private static final double HAZIR_ORAN = 0.02; // 10-31: toparlanma asiminda cikan toplar uzun gidiyordu
  private static final double HAZIR_MIN_RPM = 40;
  private static final double DUSUS_DURDUR_ORAN = 0.06;
  private static final boolean DUSUSTE_BEKLE = true; // false: bir kez hazır olunca durmadan besle
  // 10-31 sahada: "biri uzun biri kısa". Atıcıya yaslanan top yavaş tekerle yarım hızlanıyordu.
  // Hızlanırken ve her top sonrası besleme kısa süre TERS döner, top atıcıdan uzaklaşır.
  private static final double GERI_CEK_HIZ = 0.3;   // besleme ters (FEED_SPEED'in tersi yönde)
  private static final double GERI_CEK_ILK_S = 0.4; // atış başında
  private static final double GERI_CEK_ARA_S = 0.15; // her top sonrası

  private final SparkMax feederLeft = new SparkMax(FEEDER_LEFT_ID, MotorType.kBrushless);
  private final SparkMax feederRight = new SparkMax(FEEDER_RIGHT_ID, MotorType.kBrushless);
  private final SparkMax shooter = new SparkMax(SHOOTER_ID, MotorType.kBrushless);
  private final SparkMax shooter2 = new SparkMax(SHOOTER2_ID, MotorType.kBrushless);
  private final SparkMax roller = new SparkMax(ROLLER_ID, MotorType.kBrushless);
  private final SparkMax conveyor = new SparkMax(CONVEYOR_ID, MotorType.kBrushless);
  private final SparkMax arm = new SparkMax(ARM_ID, MotorType.kBrushless);

  // Mesafe (Vision/Mesafe m) -> RPM. ÖRNEK DEĞERLER: kendi ölçümlerinle değiştir.
  private final InterpolatingDoubleTreeMap rpmTablosu = new InterpolatingDoubleTreeMap();

  private final Debouncer hazirFiltre = new Debouncer(0.15, DebounceType.kRising);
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

  public UpperMechanismSubsystem() {
    // Anahtar: robot merkezi → Hub MERKEZİ (m). 10-31: eski etiket mesafesi + 0,7 ve eski 1.185
    // çarpanı içine katıldı (davranış aynı). Sahada ölçülünce bu satırlar değişecek.
    // 10-31 gece sahada ölçüldü (8'de 7 girdi): 2,64 m → 3000. Diğerleri ölçülene kadar tahmin.
    // 10-31 gece: kayarken potaya yaklaştıkça toplar uzun gidiyordu → yakın mesafe düşürüldü
    rpmTablosu.put(1.7, 2280.0);
    rpmTablosu.put(2.0, 2480.0);
    rpmTablosu.put(2.3, 2780.0);
    rpmTablosu.put(2.64, 2980.0); // 10-31 sahada: 3020 → 8/8 girdi ama huninin kısa kenarına; +30 ortalar
    rpmTablosu.put(3.7, 3570.0);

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
    // Hız ölçüm gecikmesi ~100 ms → ~20 ms (aşım ve "hazır" yanlış alarmı azalır)
    shooterCfg.encoder.uvwMeasurementPeriod(16).uvwAverageDepth(2);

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
  public void setVision(DoubleSupplier mesafe, BooleanSupplier besleIzni) {
    this.mesafe = mesafe;
    this.besleIzni = besleIzni;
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

  @Override
  public void periodic() {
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
  public Command shootWhenReadyCommand() {
    return runOnce(() -> {
      besleniyor = false;
      beslemeBekliyor = false;
      shooterI = 0;
      hazirFiltre.calculate(false);
      geriCekSure = GERI_CEK_ILK_S;
      geriCekZaman.restart();
      atisSuresi.restart();
    }).andThen(run(this::atisDongusu)).finallyDo(this::stop);
  }

  private double hedefRpm() {
    // Mesafe: vision'dan; etiket kaybolursa son görülen kısa süre tutulur
    double m = mesafe.getAsDouble();
    double simdi = Timer.getFPGATimestamp();
    if (!Double.isNaN(m)) {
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
    return Math.min(rpmTablosu.get(m) * RPM_CARPANI, MAX_HEDEF_RPM);
  }

  private double shooterRpm() {
    return Math.abs(shooter.getEncoder().getVelocity());
  }

  private void atisDongusu() {
    atisAktif = true;
    double hedef = hedefRpm();
    double olculen = shooterRpm();
    double hata = hedef - olculen;

    double volt;
    if (hata > Math.max(BANG_ESIK_RPM, 0.12 * hedef)) {
      volt = 12.0; // top sonrası / ilk kalkış: en hızlı toparlan
    } else {
      shooterI = MathUtil.clamp(shooterI + SHOOTER_KI * hata * 0.02, -SHOOTER_I_MAX_V,
          SHOOTER_I_MAX_V);
      volt = SHOOTER_KS + SHOOTER_KV * hedef + SHOOTER_KP * hata + shooterI;
    }
    // 10-31: gezerken hedef rpm düşüyor ama volan fren yapamıyordu → toplar uzun. Ters voltajla fren.
    if (hata < -Math.max(80, 0.04 * hedef)) {
      volt = -4.0;
    }
    volt = MathUtil.clamp(volt, -4.0, 12.0);
    shooter.setVoltage(SHOOTER_DIR * volt);

    double pencere = Math.max(HAZIR_MIN_RPM, HAZIR_ORAN * hedef);
    // Akü zayıfsa tam hedefe çıkamayabilir: 1,5 s sonra %6 içindeyse yine hazır say
    if (atisSuresi.hasElapsed(1.5)) {
      pencere = Math.max(pencere, 0.06 * hedef);
    }
    boolean hizTamam = hazirFiltre.calculate(Math.abs(hata) <= pencere);
    boolean izin = besleIzni.getAsBoolean();
    if (hizTamam && izin) {
      if (!besleniyor) {
        System.out.println(String.format("KALIBRASYON rpmTablosu.put(%.2f, %.0f);",
            SmartDashboard.getNumber("Atis/Kullanilan mesafe", -1), hedef));
      }
      besleniyor = true;
      beslemeBekliyor = false;
    } else if (besleniyor && DUSUSTE_BEKLE && !beslemeBekliyor
        && olculen < hedef * (1.0 - DUSUS_DURDUR_ORAN)) {
      beslemeBekliyor = true; // top hızı düşürdü: toparlanana kadar sıradaki topu tut
      geriCekSure = GERI_CEK_ARA_S;
      geriCekZaman.restart();
    }
    boolean geriCek = !geriCekZaman.hasElapsed(geriCekSure) && (!besleniyor || beslemeBekliyor);
    boolean besle = besleniyor && !beslemeBekliyor && !beslemeKapali;
    if (beslemeBekliyor && hizTamam) {
      beslemeBekliyor = false;
    }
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
    return run(() -> {
      double hedef = hedefRpm();
      double hata = hedef - shooterRpm();
      double volt = hata > BANG_ESIK_RPM ? 12.0 : SHOOTER_KS + SHOOTER_KV * hedef + SHOOTER_KP * hata;
      shooter.setVoltage(SHOOTER_DIR * MathUtil.clamp(volt, 0.0, 12.0));
      feederLeft.set(0);
      conveyor.set(0);
    });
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