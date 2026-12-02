package frc.sirius;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.sirius.Constants.OI;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Preferences;
import frc.sirius.commands.AimDrive;
import frc.sirius.commands.OtoGit;
import frc.sirius.commands.TeleopSwerve;
import frc.sirius.subsystems.LedSubsystem;
import frc.sirius.subsystems.SwerveSubsystem;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import frc.sirius.subsystems.UpperMechanismSubsystem;
import frc.sirius.subsystems.VisionSubsystem;

public class RobotContainer {
  // ---------------- Otonom ayarları ----------------
  private static final double OTONOM_GERI_MESAFE_M = 1.5;     // yaklaşık 3 insan adımı (3 x 0.75 m)
  private static final double OTONOM_GERI_HIZ_MPS = 1.0;       // geri giderken hız (m/s)
  private static final double OTONOM_GERI_ZAMAN_ASIMI_S = 4.0; // odometri şaşarsa en fazla bu kadar git
  private static final double OTONOM_ETIKET_BEKLEME_S = 1.0;   // etiketi bulup hizalanmayı bekleme

  private final SwerveSubsystem swerve = new SwerveSubsystem();
  private final UpperMechanismSubsystem upper = new UpperMechanismSubsystem();
  private final VisionSubsystem vision = new VisionSubsystem();
  private final CommandXboxController driver = new CommandXboxController(OI.DRIVER_PORT);
  private final LedSubsystem led =
      new LedSubsystem(upper, vision, () -> driver.getLeftTriggerAxis() > 0.5);

  private final SendableChooser<Command> otonomSecici = new SendableChooser<>();

  // ---------------- Uzaktan komut (NetworkTables "Uzak/") ----------------
  // Yalnız TELEOP ENABLED iken çalışır (Enable'ı ve acil durdurmayı Driver Station'daki insan
  // yapar). Her komut süre sınırlı; Driver Station disable edince hepsi durur.
  // Tur: saha (A=x B=y C=yön derece, sahada mutlak) · git (A=ileri m, B=yan m, C=açı derece, D=hız m/s ≤1.5) · nisan · at (C=süre s)
  //      al (A=süre s) · dur · oto (A: 0=Orta 1=Sol 2=Sag) · sifirla (gyro+konum)
  private final NetworkTable uzak = NetworkTableInstance.getDefault().getTable("Uzak");
  private double uzakSonNo = Double.NaN;
  private Command uzakKomut;
  private boolean uzakHedefIceride = false;
  // [CANLI 11-25] Canlı sürüş: "no;hiz;vx;vy;omegaDerece/s;süre" (robot göreli, +x ileri, +y sola, +omega sola).
  // PC'deki canli_sunucu bunu ~10 Hz yeni no ile yineler; tek bir sürekli komut hedefi günceller (yeniden kurulmaz,
  // takılma yok). Yenisi gelmezse süre (≤0,5 s) dolunca kendiliğinden durur = doğal ölü adam.
  private double hizVx = 0, hizVy = 0, hizW = 0, hizBitis = 0;
  private Command hizKomut;
  // [CANLI 11-25] Yön tutma (sürücü YonTut'un aynısı, aynı Preferences: Surus/YonTut, Surus/YonTutP). Ölçüm: ham düz
  // gidişte robot 0,6-1 m'de 1-2,5° kendiliğinden dönüyordu (zemin/teker); dönüş istenmiyorsa gyro ile yön sabit.
  private final edu.wpi.first.math.controller.PIDController hizYonPid =
      new edu.wpi.first.math.controller.PIDController(4.0, 0, 0);
  private Double hizYonHedef = null;

  private double hizYonTut() {
    if (!Ayar.yonTut() || Math.abs(hizW) > 1e-3) {
      hizYonHedef = null;
      return hizW;
    }
    double yaw = swerve.getYaw().getRadians();
    if (hizYonHedef == null) {
      hizYonHedef = yaw;
    }
    if (Math.hypot(hizVx, hizVy) < 0.02) {
      return 0.0; // dururken düzeltme yapma, teker sürtmesin
    }
    hizYonPid.setP(Ayar.yonTutP());
    double d = MathUtil.clamp(hizYonPid.calculate(yaw, hizYonHedef), -2.0, 2.0);
    swerve.sapmaDuzeltmeBildir(d); // [SAPMA 11-25]
    return d;
  }

  // ---------------- [SURUCU 11-26] Sürücü göstergeleri ----------------
  // Rasi: "atışa hazır göstergelerini, nişan tamam, hepsini yapın". SmartDashboard'da tek grup: Surucu/.
  // RT'ye basınca atış: hedef görünür + menzilde + nişan tamam ise hemen hıza çıkar, hız tamam olunca besler.
  private static final double MENZIL_MIN_M = 1.4, MENZIL_MAX_M = 4.5; // RPM tablosunun ölçülü aralığı

  public void gostergeler() {
    boolean hedef = vision.hedefVarMi() || vision.pozHedefVarMi();
    double m = vision.getMesafeM();
    boolean menzil = !Double.isNaN(m) && m >= MENZIL_MIN_M && m <= MENZIL_MAX_M;
    boolean nisan = hedef && vision.atisIcinHizaliMi();
    boolean hiz = upper.hizTamamMi();
    boolean hazir = hedef && menzil && nisan && (!upper.atisAktifMi() || hiz);
    SmartDashboard.putBoolean("Surucu/ATISA HAZIR", hazir);
    SmartDashboard.putBoolean("Surucu/1 Hedef gorunuyor", hedef);
    SmartDashboard.putBoolean("Surucu/2 Menzilde (1,4-4,5 m)", menzil);
    SmartDashboard.putBoolean("Surucu/3 Nisan tamam", nisan);
    SmartDashboard.putBoolean("Surucu/4 Atici hizi tamam", hiz);
    SmartDashboard.putNumber("Surucu/Mesafe m", Double.isNaN(m) ? -1 : Math.round(m * 100) / 100.0);
    SmartDashboard.putNumber("Surucu/Top sayisi", upper.getTopSayisi());
    SmartDashboard.putNumber("Surucu/Aku V",
        Math.round(edu.wpi.first.wpilibj.RobotController.getBatteryVoltage() * 10) / 10.0);
    SmartDashboard.putBoolean("Surucu/Aku koruma (yavas)", swerve.akuKorumadaMi());
    SmartDashboard.putString("Surucu/Surus kipi", Ayar.sahaYonlu() ? "SAHA yonlu" : "ROBOT yonlu");
    SmartDashboard.putString("Surucu/Kol", upper.getKolDurum());
  }

  public RobotContainer() {
    // Etiket görünüyorsa hizalı olana kadar bekle, görünmüyorsa beklemeden besle.
    upper.setVision(vision::getMesafeM, vision::atisIcinHizaliMi, vision::atisaDevamMi);
    vision.setPozKaynagi(swerve::getPose, swerve::sahaKonumuVarMi);
    vision.setSahaHizi(swerve::getSahaHizi);
    vision.setKonumAlici(swerve::kameraKonumu);
    vision.setYuzAlici(swerve::antrenmanYuzu);

    // Xbox: çubuk ileri = negatif Y, sola = negatif X → işaretleri çeviriyoruz.
    swerve.setDefaultCommand(new TeleopSwerve(
        swerve,
        () -> -driver.getLeftY(),   // ileri/geri
        () -> -driver.getLeftX(),   // sağ/sol
        () -> -driver.getRightX(),  // dönüş
        () -> driver.leftBumper().getAsBoolean(),     // yavaş kip
        () -> driver.rightBumper().getAsBoolean(),    // TURBO: RB basılı (işaret parmağı, çubuktan el kalkmaz)
        () -> driver.getLeftTriggerAxis() > 0.5));    // 11-28: LT (top alma) basılıyken yavaş (Surus/AlmaHiz)

    upper.setDefaultCommand(upper.beklemeCommand());

    // X basılıyken tekerler çapraz kilitlenir
    driver.x().whileTrue(Commands.run(swerve::xKilit, swerve));

    // LT (sol tetik): içeri alma (roller + konveyör)
    driver.leftTrigger(0.5).whileTrue(upper.intakeCommand());

    // RT (sağ tetik): içerdekileri at: nişan al + mesafeye göre hıza çık + hazır olunca besle
    driver.rightTrigger(0.5).whileTrue(Commands.parallel(
        upper.shootWhenReadyCommand(),
        new AimDrive(swerve, vision, () -> -driver.getLeftY(), () -> -driver.getLeftX())));

    // D-pad (11-26 Rasi): aşağı = intake aç, yukarı = intake kapa,
    // sol = intake 20 derece aşağı, sağ = intake 20 derece yukarı
    driver.povDown().onTrue(Commands.runOnce(upper::kolAcmayiBaslat));
    driver.povUp().onTrue(Commands.runOnce(upper::kolKapat));
    driver.povLeft().onTrue(Commands.runOnce(() -> upper.kolItele(+1)));  // + = açılma (aşağı) yönü
    driver.povRight().onTrue(Commands.runOnce(() -> upper.kolItele(-1))); // - = kapanma (yukarı) yönü

    // A: sıkışmayı aç / dışarı at (roller + konveyör + besleme ters)
    driver.a().whileTrue(upper.ejectCommand());

    // B: MANUEL atış (kamera yok): robotu potaya elle çevir, potadan ~2,6 m'de bas.
    // Sabit mesafe hızına çıkar, hız tamam olunca besler. Sürüş serbest.
    driver.b().whileTrue(upper.manuelAtisCommand());

    // Y: sadece nişan al (sürerken potaya dön)
    // 11-27 Rasi: kol yerdeyken Y = kol pompası (kalk-in, intake'te kalanları içeri al); kol yukarıdayken eski
    // davranış: basılı tuttukça nişan al.
    // Commands.either swerve'i de isterdi (nişan dalı yüzünden) ve pompa sırasında sürüş dururdu: iki komut ayrı
    // tutulur, basışta hangisi gerekiyorsa o zamanlanır. Pompa yalnız üst mekanizmayı ister, sürüş serbest kalır.
    Command yPompa = upper.kolPompaCommand();
    Command yNisan = new AimDrive(swerve, vision, () -> -driver.getLeftY(), () -> -driver.getLeftX())
        .until(() -> !driver.y().getAsBoolean());
    driver.y().onTrue(Commands.runOnce(() -> {
      if (upper.kolAcikMi()) {
        yPompa.schedule();
      } else {
        yNisan.schedule();
      }
    }));

    // Start = gyro sıfırla
    driver.start().onTrue(Commands.runOnce(swerve::zeroGyro).ignoringDisable(true));

    // Back = saha yönlü ↔ robot yönlü
    driver.back().onTrue(Commands.runOnce(frc.sirius.Ayar::sahaYonluDegistir).ignoringDisable(true));
    // 11-26 Rasi: sürüş kipi ve gyro sıfırlama SmartDashboard'da da olsun (Shuffleboard sekmesi eski panoda kalıyordu).
    SmartDashboard.putData("Surus/Gyro sifirla",
        Commands.runOnce(swerve::zeroGyro).ignoringDisable(true).withName("Gyro 0"));
    SmartDashboard.putData("Surus/Kip degistir (SAHA-ROBOT)",
        Commands.runOnce(frc.sirius.Ayar::sahaYonluDegistir).ignoringDisable(true).withName("Kip degistir"));

    // Otonom seçici (Shuffleboard'da "Otonom")
    otonomSecici.setDefaultOption("ORTA: geri + at", pozisyonOtonom("Orta", -1.5, 0.0, 0.0, 2.7));
    otonomSecici.addOption("SOL: geri + dön + at", pozisyonOtonom("Sol", -1.5, 0.0, -25.0, 3.0));
    otonomSecici.addOption("SAG: geri + dön + at", pozisyonOtonom("Sag", -1.5, 0.0, 25.0, 3.0));
    // 11-26 Rasi: yeni otonomlar. Mesafeler Preferences "Oto/<Poz>/..." (panodan, deploy gerekmez).
    otonomSecici.addOption("ORTA: at + topla + at", toplaOtonom("Orta", -1.5, 0.0, 0.0, 2.7, 1.5, 0.0, 0.0));
    otonomSecici.addOption("SOL: at + topla + at", toplaOtonom("Sol", -1.5, 0.0, -25.0, 3.0, 1.5, 0.0, 0.0));
    otonomSecici.addOption("SAG: at + topla + at", toplaOtonom("Sag", -1.5, 0.0, 25.0, 3.0, 1.5, 0.0, 0.0));
    otonomSecici.addOption("Yerinde at + cik", yerindeAtCik());
    otonomSecici.addOption("Sadece cik (atici bozuksa)", sadeceCik());
    otonomSecici.addOption("Eski: Geri + Hedefe at", geriVeAt());
    otonomSecici.addOption("Deneme sürüşü", denemeSurusu());
    otonomSecici.addOption("Hiçbir şey yapma", Commands.none());
    SmartDashboard.putData("Otonom", otonomSecici);
    macEkrani();
  }

  /**
   * Shuffleboard "MAÇ" sekmesi: sürücünün maçta bakacağı her şey tek ekranda, düzenli.
   * Ayrıntılar (teker açıları vb.) SmartDashboard sekmesinde kalır.
   */
  private void macEkrani() {
    var tab = edu.wpi.first.wpilibj.shuffleboard.Shuffleboard.getTab("MAÇ");
    // 1. satır: otonom seçimi + büyük durum ışıkları
    tab.add("OTONOM", otonomSecici)
        .withWidget(edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets.kComboBoxChooser)
        .withPosition(0, 0).withSize(3, 1);
    tab.addBoolean("ATIŞA HAZIR", upper::atisHazirMi).withPosition(3, 0).withSize(2, 2);
    tab.addBoolean("HUB GÖRÜNÜYOR", vision::hedefVarMi).withPosition(5, 0).withSize(2, 2);
    tab.addBoolean("NİŞAN TAMAM", vision::hizaliMi).withPosition(7, 0).withSize(2, 2);
    // 2. satır: sayılar
    tab.addNumber("Hub mesafesi (m)", () -> {
      double m = vision.getMesafeM();
      return Double.isNaN(m) ? -1 : Math.round(m * 100) / 100.0;
    }).withPosition(0, 1).withSize(2, 1);
    tab.addNumber("Akü (V)", () -> Math.round(edu.wpi.first.wpilibj.RobotController
        .getBatteryVoltage() * 10) / 10.0).withPosition(0, 2).withSize(2, 1);
    tab.addString("Sürüş kipi", () -> (Ayar.sahaYonlu() ? "SAHA yönlü" : "ROBOT yönlü"))
        .withPosition(2, 2).withSize(2, 1);
    tab.addNumber("Kalan süre (s)", () -> Math.round(DriverStation.getMatchTime()))
        .withPosition(4, 2).withSize(2, 1);
    tab.addBoolean("Limelight bağlı", () -> SmartDashboard.getBoolean("Vision/Bagli", false))
        .withPosition(6, 2).withSize(2, 1);
    // Sahada kod açmadan atış ayarı: toplar UZUN gidiyorsa -25 / -50 yaz, KISA ise +25 / +50.
    // Değer robotta saklanır (kapatıp açınca kalır).
    Preferences.initDouble("Atis/OfsetRpm", 0);
    ofsetGiris = tab.add("ATIŞ AYARI (rpm)", Preferences.getDouble("Atis/OfsetRpm", 0))
        .withWidget(edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets.kTextView)
        .withPosition(0, 3).withSize(2, 1).getEntry();
    tab.addString("Son atış", () -> SmartDashboard.getString("Atis/Top kaydi", ""))
        .withPosition(2, 3).withSize(7, 1);
    // Nişan: toplar SOLA gidiyorsa +1 / +2 yaz (sağa kaydırır), SAĞA gidiyorsa -1 / -2 (derece).
    Ayar.ilkDouble("Atis/NisanSagDeg", 0);
    nisanGiris = tab.add("NİŞAN AYARI (° +sağa)", Preferences.getDouble("Atis/NisanSagDeg", 0))
        .withWidget(edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets.kTextView)
        .withPosition(0, 4).withSize(2, 1).getEntry();
    edu.wpi.first.wpilibj.shuffleboard.Shuffleboard.selectTab("MAÇ");
  }

  private edu.wpi.first.networktables.GenericEntry ofsetGiris;
  private edu.wpi.first.networktables.GenericEntry nisanGiris;

  /** Robot.java robotPeriodic'ten çağrılır. */
  public void uzakKontrol() {
    // MAÇ ekranındaki atış ayarını robota kaydet
    if (ofsetGiris != null) {
      double o = ofsetGiris.getDouble(0);
      if (Double.isFinite(o) && o != Preferences.getDouble("Atis/OfsetRpm", 0)) {
        Preferences.setDouble("Atis/OfsetRpm", MathUtil.clamp(o, -400, 400));
      }
    }
    if (nisanGiris != null) {
      double n = nisanGiris.getDouble(0);
      if (Double.isFinite(n) && n != Preferences.getDouble("Atis/NisanSagDeg", 0)) {
        Preferences.setDouble("Atis/NisanSagDeg", MathUtil.clamp(n, -8, 8));
        frc.sirius.KaraKutu.olay("NISAN AYARI " + n);
      }
    }
    // Kol titreşimi: atış hazır ve top gidiyor → hafif titreşim (sürücü ekrana bakmadan bilir)
    driver.getHID().setRumble(RumbleType.kBothRumble,
        DriverStation.isTeleopEnabled() && upper.atisHazirMi() ? 0.4 : 0.0);
    // Sürekli güvenlik: uzaktan komut çalışırken robot sınırı 15 cm aşarsa hemen dur
    if (uzakKomut != null && uzakKomut.isScheduled() && !uzakHedefIceride
        && !swerve.guvenliMi(swerve.getPose().getTranslation(), SwerveSubsystem.GUVENLI_R + 0.15)) {
      uzakKomut.cancel();
      swerve.stop();
      upper.stop();
      uzak.getEntry("Durum").setString("DURDU: güvenlik sınırı aşıldı " + swerve.getPose());
    }
    // Tek satır komut (sıra karışmasın): "no;tur;A;B;C;D"
    String[] p = uzak.getEntry("Komut").getString("").split(";");
    double no;
    try {
      no = Double.parseDouble(p[0]);
    } catch (Exception e) {
      no = -1; // henüz komut yok
    }
    if (no == -1) {
      uzakSonNo = -1;
      return;
    }
    if (Double.isNaN(uzakSonNo)) { // açılışta eski komutu çalıştırma
      uzakSonNo = no;
      return;
    }
    if (no == uzakSonNo) {
      return;
    }
    uzakSonNo = no;
    String tur = p.length > 1 ? p[1] : "";
    double[] v = new double[4];
    for (int i = 0; i < 4 && i + 2 < p.length; i++) {
      try {
        v[i] = Double.parseDouble(p[i + 2]);
      } catch (Exception e) {
        v[i] = 0;
      }
    }
    if (!DriverStation.isTeleopEnabled()) {
      uzak.getEntry("Durum").setString("RED: robot teleop enabled değil (" + tur + ")");
      return;
    }
    double a = v[0];
    double b = v[1];
    double c = v[2];
    double d = v[3];
    if (tur.equals("hiz")) { // [CANLI 11-25]
      // Çemberin dışındaysa reddet: yoksa sürekli denetim her döngü iptal eder, robot 20 ms'lik vuruşlarla sarsılır.
      if (!swerve.guvenliMi(swerve.getPose().getTranslation(), SwerveSubsystem.GUVENLI_R + 0.15)) {
        if (uzakKomut != null) {
          uzakKomut.cancel();
        }
        swerve.stop();
        uzak.getEntry("Durum").setString("RED: canlı sürüş güvenlik çemberi dışında, önce merkez " + swerve.getPose());
        return;
      }
      double vmax = MathUtil.clamp(Preferences.getDouble("Uzak/MaxHiz", 0.5), 0, 1.5);
      hizVx = MathUtil.clamp(a, -vmax, vmax);
      hizVy = MathUtil.clamp(b, -vmax, vmax);
      hizW = Math.toRadians(MathUtil.clamp(c, -90, 90));
      hizBitis = edu.wpi.first.wpilibj.Timer.getFPGATimestamp() + MathUtil.clamp(d > 0 ? d : 0.3, 0.05, 0.5);
      if (hizKomut == null) {
        hizKomut = Commands.run(() -> swerve.drive(hizVx, hizVy, hizYonTut(), false), swerve)
            .beforeStarting(() -> hizYonHedef = null)
            .until(() -> edu.wpi.first.wpilibj.Timer.getFPGATimestamp() > hizBitis)
            .finallyDo(() -> swerve.stop());
      }
      if (uzakKomut != hizKomut || !hizKomut.isScheduled()) {
        if (uzakKomut != null) {
          uzakKomut.cancel();
        }
        uzakHedefIceride = false; // canlı sürüşte güvenlik çemberi sürekli denetlenir
        uzakKomut = hizKomut;
        uzakKomut.schedule();
      }
      uzak.getEntry("Durum").setString("CANLI hiz " + hizVx + " " + hizVy + " " + c);
      return;
    }
    // [DENEY 11-25] Mekanizma keşfi: "no;d<motor>;volt;süre;akımA" (motor: kol, roller, konveyor, besleme, atici).
    // Aynı motor için yinelenen komut hedefi günceller (akış), ilk komut deney komutunu başlatır. Sınırlar
    // UpperMechanismSubsystem.deneyAyarla'da (kol ≤4 V ve açı aralığı, süre ≤3 s, akım sınırı tutunca durur).
    if (tur.startsWith("d") && upper.deneyMotorVar(tur.substring(1))) {
      String ad = tur.substring(1);
      boolean surer = upper.deneyAktif(ad) && uzakKomut != null && uzakKomut.isScheduled();
      if (!surer && uzakKomut != null) {
        uzakKomut.cancel();
      }
      String r = upper.deneyAyarla(ad, a, b, c);
      if (!r.startsWith("RED") && !surer) {
        uzakHedefIceride = true; // robot yerinden oynamaz: çember denetimi gerekmez
        uzakKomut = upper.deneyKomutu();
        uzakKomut.schedule();
      }
      uzak.getEntry("Durum").setString("DENEY " + r);
      return;
    }
    if (tur.equals("kolsifir")) { // [DENEY 11-25] kol kapalı dayanaktayken sayaç = 0
      upper.kolSayaciSifirla();
      uzak.getEntry("Durum").setString("BITTI kolsifir");
      return;
    }
    if (uzakKomut != null) {
      uzakKomut.cancel();
    }
    // Güvenlik sınırı: hedef merkezden 1,75 m dışındaysa reddet
    edu.wpi.first.math.geometry.Translation2d hedefXY = null;
    if (tur.equals("git")) {
      hedefXY = swerve.getPose().transformBy(new edu.wpi.first.math.geometry.Transform2d(
          a, b, new edu.wpi.first.math.geometry.Rotation2d())).getTranslation();
    } else if (tur.equals("saha")) {
      hedefXY = new edu.wpi.first.math.geometry.Translation2d(a, b);
    }
    if (hedefXY != null && !swerve.guvenliMi(hedefXY)) {
      uzak.getEntry("Durum").setString("RED: güvenlik sınırı dışı " + hedefXY + " merkez="
          + swerve.getGuvenliMerkez());
      return;
    }
    // Hedefi sınır içinde olan git/saha komutu dışarıdan içeri dönebilir (sürekli kontrol atlanır)
    uzakHedefIceride = hedefXY != null;
    Command k;
    switch (tur) {
      case "git" -> {
        double hiz = Math.min(1.5, d > 0 ? d : 0.8);
        k = new OtoGit(swerve, () -> a, () -> b, () -> c, () -> hiz).withTimeout(8.0);
      }
      case "saha" -> {
        double hiz = Math.min(1.5, d > 0 ? d : 0.8);
        k = OtoGit.sahaya(swerve, a, b, c, hiz).withTimeout(10.0);
      }
      case "nisan" -> k = new AimDrive(swerve, vision, () -> 0, () -> 0).withTimeout(3.0);
      case "at" -> k = Commands.parallel(upper.shootWhenReadyCommand(),
          new AimDrive(swerve, vision, () -> 0, () -> 0)).withTimeout(c > 0 ? Math.min(c, 15) : 5);
      case "isin" -> k = upper.atisHizTestCommand(Math.min(a, 5400)).withTimeout(c > 0 ? Math.min(c, 8) : 4);
      case "gezat" -> { // test: sağa sola gezerken kilitlen + at (A = tepe hız m/s)
        double tepe = Math.min(Math.abs(a), 1.5);
        edu.wpi.first.wpilibj.Timer tz = new edu.wpi.first.wpilibj.Timer();
        double olcek = frc.sirius.Constants.ModuleHw.MAX_SPEED_MPS * 0.5;
        k = Commands.parallel(upper.shootWhenReadyCommand(),
            new AimDrive(swerve, vision, () -> 0,
                () -> tepe * Math.sin(2 * Math.PI * tz.get() / 2.4) / olcek))
            .beforeStarting(tz::restart).withTimeout(c > 0 ? Math.min(c, 10) : 6);
      }
      case "kayat" -> { // test: önce yerinde kilitlen+hızlan, sonra düz yana kay (A m/s, + sola) ve at
        double hiz = MathUtil.clamp(a, -1.5, 1.5);
        edu.wpi.first.wpilibj.Timer tk = new edu.wpi.first.wpilibj.Timer();
        double olcek = frc.sirius.Constants.ModuleHw.MAX_SPEED_MPS * 0.7;
        // AimDrive ölü bölgeyi (0.12) yeniden ölçekliyor: tersini uygula
        double cubuk = Math.copySign(0.12 + 0.88 * Math.abs(hiz) / olcek, hiz);
        k = Commands.parallel(upper.shootWhenReadyCommand(),
            new AimDrive(swerve, vision, () -> 0, () -> tk.get() < b ? 0 : cubuk))
            .beforeStarting(tk::restart).withTimeout(c > 0 ? Math.min(c, 6) : 3.5);
      }
      case "al" -> k = upper.intakeCommand().withTimeout(a > 0 ? Math.min(a, 10) : 3);
      // 11-27: kol uzaktan (A=1 aç 80°, A=0 kapat) — ajan topları kendi toplasın diye
      case "kol" -> k = Commands.runOnce(a >= 0.5 ? upper::kolAcmayiBaslat : upper::kolKapat);
      // [CANLI 11-25] Topları atmadan geri ver (kol A tuşunun aynısı): roller + konveyör + besleme ters, ≤3 s.
      case "bosalt" -> k = upper.ejectCommand().withTimeout(MathUtil.clamp(a > 0 ? a : 1.5, 0.3, 3.0));
      case "oto" -> k = (a == 1 ? pozisyonOtonom("Sol", -1.5, 0.0, -25.0, 3.0)
          : a == 2 ? pozisyonOtonom("Sag", -1.5, 0.0, 25.0, 3.0)
          : pozisyonOtonom("Orta", -1.5, 0.0, 0.0, 2.7)).withTimeout(15.0)
          .beforeStarting(() -> upper.setKuru(d == 1))
          .finallyDo(() -> upper.setKuru(false));
      case "sifirla" -> k = Commands.runOnce(swerve::zeroGyro, swerve);
      case "merkez" -> k = Commands.runOnce(swerve::guvenliMerkeziBurasiYap);
      default -> k = Commands.runOnce(() -> {
        swerve.stop();
        upper.stop();
      }, swerve, upper);
    }
    final String ad = tur;
    uzakKomut = k.finallyDo(i -> uzak.getEntry("Durum").setString(
        "BITTI " + ad + (i ? " (kesildi/süre)" : "") + " poz=" + swerve.getPose()));
    uzak.getEntry("Durum").setString("CALISIYOR " + tur);
    System.out.println("UZAK " + tur + " " + a + " " + b + " " + c + " " + d);
    uzakKomut.schedule();
  }

  /** Robot.java otonom başlarken bunu çağırıp schedule eder. */
  public Command getAutonomousCommand() {
    return otonomSecici.getSelected();
  }

  /**
   * Otonom: ortadan başla, robot yönlü yaklaşık 3 adım (2,25 m) geri git, Limelight ile Hub'a
   * hizalan, sonra otonom bitene kadar mesafeye göre at (dipte kalan toplar da atılır).
   */
  private Command geriVeAt() {
    Pose2d[] baslangic = {null};
    Command geri = Commands.run(() -> swerve.drive(-OTONOM_GERI_HIZ_MPS, 0, 0, false), swerve)
        .beforeStarting(() -> baslangic[0] = swerve.getTekerPose())
        .until(() -> baslangic[0] != null
            && swerve.getTekerPose().getTranslation().getDistance(baslangic[0].getTranslation())
                >= OTONOM_GERI_MESAFE_M)
        .withTimeout(OTONOM_GERI_ZAMAN_ASIMI_S)
        .finallyDo(swerve::stop);

    // Hizalama ve atış otonom bitene kadar sürer (süre sınırı yok; Driver Station keser).
    Command atis = Commands.deadline(
        Commands.sequence(
            Commands.waitUntil(vision::hizaliMi).withTimeout(OTONOM_ETIKET_BEKLEME_S),
            upper.shootWhenReadyCommand()),
        new AimDrive(swerve, vision, () -> 0, () -> 0));

    return Commands.sequence(
        // Kolu otonomda da indirmek istersen alttaki satırın yorumunu kaldır:
        // Commands.runOnce(upper::kolAcmayiBaslat),
        geri,
        atis);
  }

  private static double pref(String ad, double varsayilan) {
    Ayar.ilkDouble(ad, varsayilan);
    return Preferences.getDouble(ad, varsayilan);
  }

  /**
   * 3 pozisyon otonomu. Değerler robotta kalıcı (Preferences "Oto/<Poz>/..."), deploy gerekmez:
   * IleriM (- = geri), YanM (+ = sola), AciDeg (+ = sola dön, Hub'ı kabaca görsün diye),
   * YedekMesafeM (Limelight Hub'ı göremezse atış bu mesafeye göre).
   * Akış: sürerken atıcı hızlanır → varınca Limelight ile Hub merkezine hizalan → hepsini at.
   */
  private Command pozisyonOtonom(String poz, double ileri, double yan, double aci, double yedek) {
    String k = "Oto/" + poz + "/";
    pref(k + "IleriM", ileri);
    pref(k + "YanM", yan);
    pref(k + "AciDeg", aci);
    pref(k + "YedekMesafeM", yedek);
    pref("Oto/HizMps", 1.5);

    Command git = Commands.deadline(
        new OtoGit(swerve, () -> pref(k + "IleriM", ileri), () -> pref(k + "YanM", yan),
            () -> pref(k + "AciDeg", aci), () -> pref("Oto/HizMps", 1.5)).withTimeout(4.0),
        upper.spinUpCommand());

    Command atis = Commands.deadline(
        Commands.sequence(
            Commands.waitUntil(vision::hizaliMi).withTimeout(1.5),
            upper.shootWhenReadyCommand()),
        new AimDrive(swerve, vision, () -> 0, () -> 0));

    return Commands.sequence(
        Commands.runOnce(() -> {
          SmartDashboard.putBoolean("Atis/Kalibrasyon modu", false);
          SmartDashboard.putNumber("Atis/Mesafe m", pref(k + "YedekMesafeM", yedek));
          System.out.println("OTONOM " + poz);
        }),
        git,
        atis).withName("Oto " + poz);
  }

  // ---------------- [OTONOM 11-26] ----------------
  // Atış "bitti" = en az bir top atıldı ve Oto/BosBekleS boyunca yeni top çıkmadı, ya da Oto/AtisMaxS doldu.
  // Böylece atış sonsuza kadar sürmez, toplamaya geçilebilir. (Eski pozisyon otonomları aynen duruyor.)
  private Command sinirliAtis(double maxVarsayilan) {
    pref("Oto/BosBekleS", 1.2);
    pref("Oto/AtisMaxS", maxVarsayilan);
    int[] son = {0};
    double[] degisti = {0};
    edu.wpi.first.wpilibj.Timer sure = new edu.wpi.first.wpilibj.Timer();
    Command atis = Commands.deadline(
        Commands.sequence(
            Commands.waitUntil(vision::hizaliMi).withTimeout(1.5),
            upper.shootWhenReadyCommand()),
        new AimDrive(swerve, vision, () -> 0, () -> 0));
    return atis
        .beforeStarting(() -> {
          son[0] = upper.getTopSayisi();
          degisti[0] = -1;
          sure.restart();
        })
        .until(() -> {
          int n = upper.getTopSayisi();
          if (n != son[0]) {
            son[0] = n;
            degisti[0] = sure.get();
          }
          return (degisti[0] >= 0 && sure.get() - degisti[0] > pref("Oto/BosBekleS", 1.2))
              || sure.get() > pref("Oto/AtisMaxS", maxVarsayilan);
        })
        .finallyDo(() -> {
          upper.stop();
          swerve.stop();
        });
  }

  /**
   * Pozisyon otonomu + toplama: (1) git + atıcı hızlanır, (2) sınırlı atış, (3) kol iner, intake çalışarak
   * TopIleriM/TopYanM/TopAciDeg kadar git (göreli, robot yönlü), (4) atış yerine geri dön (tekerlek odometrisi),
   * (5) kalan süre boyunca hizalan + at. Top yerleri sahaya göre Preferences'tan ayarlanır.
   */
  private Command toplaOtonom(String poz, double ileri, double yan, double aci, double yedek,
      double topIleri, double topYan, double topAci) {
    String k = "Oto/" + poz + "/";
    pref(k + "IleriM", ileri);
    pref(k + "YanM", yan);
    pref(k + "AciDeg", aci);
    pref(k + "YedekMesafeM", yedek);
    pref(k + "TopIleriM", topIleri);
    pref(k + "TopYanM", topYan);
    pref(k + "TopAciDeg", topAci);
    pref("Oto/HizMps", 1.5);
    pref("Oto/TopHizMps", 1.0);
    pref("Oto/TopBekleS", 0.6);

    Pose2d[] atisYeri = {null};
    Transform2d[] donus = {new Transform2d()};

    Command git = Commands.deadline(
        new OtoGit(swerve, () -> pref(k + "IleriM", ileri), () -> pref(k + "YanM", yan),
            () -> pref(k + "AciDeg", aci), () -> pref("Oto/HizMps", 1.5)).withTimeout(4.0),
        upper.spinUpCommand());

    Command topla = Commands.deadline(
        Commands.sequence(
            new OtoGit(swerve, () -> pref(k + "TopIleriM", topIleri), () -> pref(k + "TopYanM", topYan),
                () -> pref(k + "TopAciDeg", topAci), () -> pref("Oto/TopHizMps", 1.0)).withTimeout(4.0),
            Commands.waitSeconds(pref("Oto/TopBekleS", 0.6))),
        upper.intakeCommand());

    Command geriDon = Commands.sequence(
        Commands.runOnce(() -> donus[0] = atisYeri[0] == null ? new Transform2d()
            : new Transform2d(swerve.getTekerPose(), atisYeri[0])),
        Commands.deadline(
            new OtoGit(swerve, () -> donus[0].getX(), () -> donus[0].getY(),
                () -> donus[0].getRotation().getDegrees(), () -> pref("Oto/HizMps", 1.5)).withTimeout(4.0),
            upper.spinUpCommand()));

    Command sonAtis = Commands.deadline(
        Commands.sequence(
            Commands.waitUntil(vision::hizaliMi).withTimeout(1.5),
            upper.shootWhenReadyCommand()),
        new AimDrive(swerve, vision, () -> 0, () -> 0));

    return Commands.sequence(
        Commands.runOnce(() -> {
          SmartDashboard.putBoolean("Atis/Kalibrasyon modu", false);
          SmartDashboard.putNumber("Atis/Mesafe m", pref(k + "YedekMesafeM", yedek));
          System.out.println("OTONOM topla " + poz);
        }),
        git,
        Commands.runOnce(() -> atisYeri[0] = swerve.getTekerPose()),
        sinirliAtis(4.0),
        Commands.runOnce(upper::kolAcmayiBaslat),
        topla,
        geriDon,
        sonAtis).withName("Oto topla " + poz);
  }

  /** Robot hub'a yakın başlar: yerinde hizalan + at, sonra Oto/CikM kadar geri çık (bölgeden çıkış puanı). */
  private Command yerindeAtCik() {
    pref("Oto/CikM", -1.5);
    return Commands.sequence(
        Commands.deadline(Commands.waitSeconds(1.0), upper.spinUpCommand()),
        sinirliAtis(6.0),
        new OtoGit(swerve, () -> pref("Oto/CikM", -1.5), () -> 0, () -> 0, () -> pref("Oto/HizMps", 1.5))
            .withTimeout(4.0)).withName("Oto yerinde at + cik");
  }

  /** Atıcı bozuksa: yalnız Oto/CikM kadar git (bölgeden çıkış). */
  private Command sadeceCik() {
    pref("Oto/CikM", -1.5);
    return new OtoGit(swerve, () -> pref("Oto/CikM", -1.5), () -> 0, () -> 0, () -> pref("Oto/HizMps", 1.5))
        .withTimeout(5.0).withName("Oto sadece cik");
  }

  public Command denemeSurusu() {
    return Commands.sequence(
        adim("1-ileri", 0.4, 0, 0),
        adim("2-dur", 0, 0, 0),
        adim("3-sola", 0, 0.4, 0),
        adim("4-dur", 0, 0, 0),
        adim("5-sola-don", 0, 0, 1.0),
        adim("6-dur", 0, 0, 0),
        adim("7-geri", -0.4, 0, 0),
        Commands.runOnce(() -> {
          swerve.stop();
          System.out.println("DENEME bitti");
        }, swerve));
  }

  private Command adim(String ad, double vx, double vy, double omega) {
    int[] n = {0};
    return Commands.run(() -> {
      swerve.drive(vx, vy, omega, false);
      if (n[0]++ % 10 == 0) {
        System.out.println("DENEME " + ad + " " + swerve.ozet());
      }
    }, swerve).beforeStarting(() -> n[0] = 0).withTimeout(2.0);
  }

  public void hizala() {
    swerve.hizala();
  }

  public void stopDrive() {
    swerve.stop();
    upper.stop();
  }

  public void resyncModules() {
    swerve.resyncModules();
  }
}
