package frc.sirius.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.sirius.Constants;
import frc.sirius.Constants.Chassis;
import frc.sirius.Constants.Gyro;
import frc.sirius.Constants.ModuleHw;

public class SwerveSubsystem extends SubsystemBase {
  // Sıra Constants.Chassis.KINEMATICS ile aynı: ÖN SOL, ÖN SAĞ, ARKA SOL, ARKA
  // SAĞ
  private final SwerveModule[] modules = {
      new SwerveModule(Constants.FRONT_LEFT),
      new SwerveModule(Constants.FRONT_RIGHT),
      new SwerveModule(Constants.BACK_LEFT),
      new SwerveModule(Constants.BACK_RIGHT)
  };

  private final Pigeon2 gyro = new Pigeon2(Gyro.PIGEON_CAN_ID, new CANBus(Gyro.CAN_BUS));
  // 10-31: teker+gyro odometrisi + Limelight saha konumu (etiket görünce düzeltir)
  private final SwerveDrivePoseEstimator odometry;
  // Yalnız teker + gyro (kamera YOK). Otonomdaki "şu kadar geri git" gibi göreli hareketler bunu
  // kullanır: kamera konumu sonradan zıplasa da hareket bozulmaz (11-01 Q15: otonom başında kamera
  // etiket görmüyordu, ilk görüşte konum 13 m zıpladı, robot potaya doğru sürdü).
  private final edu.wpi.first.math.kinematics.SwerveDriveOdometry tekerOdometri;
  private boolean sahaKonumuVar = false;
  private final Field2d saha = new Field2d();
  private double sonYazilanGyro = 0;
  private int hizalaSayac = 0;

  private int gyroSifirSayac = 0;

  public int getGyroSifirSayac() {
    return gyroSifirSayac;
  }

  public SwerveSubsystem() {
    sapmaYukle(); // [SAPMA 11-25]
    gyro.setYaw(0);
    odometry = new SwerveDrivePoseEstimator(Chassis.KINEMATICS, getYaw(), getPositions(),
        new Pose2d(), VecBuilder.fill(0.05, 0.05, Math.toRadians(1)),
        VecBuilder.fill(0.3, 0.3, Math.toRadians(30)));
    tekerOdometri = new edu.wpi.first.math.kinematics.SwerveDriveOdometry(Chassis.KINEMATICS,
        getYaw(), getPositions(), new Pose2d());
    SmartDashboard.putData("Saha", saha);
  }

  /**
   * Gyro açısı (saat yönünün tersi pozitif). NavX'e geçersen yalnız burayı
   * değiştir.
   */
  public Rotation2d getYaw() {
    double deg = gyro.getYaw().getValueAsDouble();
    return Rotation2d.fromDegrees(Gyro.INVERT ? -deg : deg);
  }

  /** Start tuşu: robotun şu anki yönü "ileri" olur. */
  public void zeroGyro() {
  gyroSifirSayac++;
  Pose2d once = getPose();
  Pose2d tekerOnce = getTekerPose();
  gyro.setYaw(0);
  tekerOdometri.resetPosition(getYaw(), getPositions(), tekerOnce);
  if (sahaKonumuVar) {
    // Sahadaki konum/yön korunur: yalnız sürücünün "ileri"si değişir (kamera nişanı bozulmaz)
    odometry.resetPosition(getYaw(), getPositions(), once);
  } else {
    odometry.resetPosition(getYaw(), getPositions(),
        new Pose2d(once.getTranslation(), new Rotation2d()));
  }
}

  /**
   * @param xMps ileri (+) m/s, @param yMps sola (+) m/s, @param omegaRadPs sola
   *             dönüş (+)
   */
  // ---------------- [SAPMA 11-25] Canlı sapma öğrenme ----------------
  // Ölçüm 11-25: düz giderken robot 0,6-1 m'de 1-2,5° kendiliğinden dönüyordu (teker/zemin). Yön tutucular
  // (sürücü YonTut, uzak hiz, OtoGit) bunu hata oluştuktan sonra düzeltiyordu. Burada robot göreli gidiş yönüne
  // göre 8 dilimde "bu yöne 1 m/s giderken gereken dönüş düzeltmesi" (rad/s per m/s) öğrenilir ve her sürüş
  // komutuna baştan eklenir; tutucuların düzeltmesi sıfıra iner. Öğrenme: tutucular düzeltmelerini bildirir.
  // Kapatma: Preferences Surus/SapmaOgren=false. Kayıt: disabled'a geçince Preferences Sapma/K0..K7.
  private static final int SAPMA_DILIM = 8;
  private final double[] sapmaK = new double[SAPMA_DILIM];
  private double sonVx = 0, sonVy = 0, sonFF = 0;
  private boolean sapmaKirli = false;

  private void sapmaYukle() {
    edu.wpi.first.wpilibj.Preferences.initBoolean("Surus/SapmaOgren", true);
    edu.wpi.first.wpilibj.Preferences.initDouble("Surus/SapmaOgrenHiz", 0.02);
    for (int i = 0; i < SAPMA_DILIM; i++) {
      sapmaK[i] = edu.wpi.first.wpilibj.Preferences.getDouble("Sapma/K" + i, 0.0);
    }
  }

  private boolean sapmaAcik() {
    return edu.wpi.first.wpilibj.Preferences.getBoolean("Surus/SapmaOgren", true);
  }

  /** Gidiş yönünün dilim konumu 0..8 (robot göreli, modül çerçevesi). */
  private static double sapmaKonum(double vx, double vy) {
    return (Math.atan2(vy, vx) + Math.PI) / (2 * Math.PI) * SAPMA_DILIM;
  }

  private double sapmaFF(double vx, double vy) {
    double v = Math.hypot(vx, vy);
    if (v < 0.05 || !sapmaAcik()) {
      return 0.0;
    }
    double a = sapmaKonum(vx, vy);
    int i0 = ((int) Math.floor(a)) % SAPMA_DILIM;
    int i1 = (i0 + 1) % SAPMA_DILIM;
    double f = a - Math.floor(a);
    return MathUtil.clamp(((1 - f) * sapmaK[i0] + f * sapmaK[i1]) * v, -0.5, 0.5);
  }

  /** Yön tutucular çağırır: yönü tutarken ve giderken uyguladıkları düzeltme (rad/s) = kalan sapma. */
  public void sapmaDuzeltmeBildir(double duzeltmeRadS) {
    double v = Math.hypot(sonVx, sonVy);
    if (v < 0.15 || !sapmaAcik() || !Double.isFinite(duzeltmeRadS)) {
      return;
    }
    double g = MathUtil.clamp(edu.wpi.first.wpilibj.Preferences.getDouble("Surus/SapmaOgrenHiz", 0.02), 0, 0.2);
    double a = sapmaKonum(sonVx, sonVy);
    int i0 = ((int) Math.floor(a)) % SAPMA_DILIM;
    int i1 = (i0 + 1) % SAPMA_DILIM;
    double f = a - Math.floor(a);
    double r = MathUtil.clamp(duzeltmeRadS, -1.0, 1.0) / v;
    sapmaK[i0] = MathUtil.clamp(sapmaK[i0] + g * (1 - f) * r, -0.3, 0.3);
    sapmaK[i1] = MathUtil.clamp(sapmaK[i1] + g * f * r, -0.3, 0.3);
    sapmaKirli = true;
  }

  // ---------------- [AKU KORUMA 11-26] ----------------
  // Ölçüm 11-26: akü 10,4 V'ta sürüşte 38 brownout (motorlar anlık kesilip tıkırdıyordu). Her sürüş yolu (teleop, uzak
  // komut, otonom) buradan geçer: voltaj Surus/AkuAltV altına inince hız çarpanı hızla yavaş mod (0,30) seviyesine iner,
  // voltaj Surus/AkuUstV üstünde AKU_BEKLE_S kalınca yavaşça geri açılır. Brownout eşiğine (5,5 V) hiç inilmesin diye.
  // 11-27 maç kaydı tekrarı (Q15-Q26): 7,5 V eşiği Q26'da 67 sn, Q19'da 130 sn yavaş mod demekti (maçı kaybettirir).
  // 6,3 / 7,5 V: Q15/18/20'de hiç, Q26'da 8 sn (yalnız brownout'a gerçekten yaklaşınca). Panodan ayarlanır.
  private static double akuAltV() {
    edu.wpi.first.wpilibj.Preferences.initDouble("Surus/AkuAltV", 6.3);
    return edu.wpi.first.wpilibj.Preferences.getDouble("Surus/AkuAltV", 6.3);
  }

  private static double akuUstV() {
    edu.wpi.first.wpilibj.Preferences.initDouble("Surus/AkuUstV", 7.5);
    return edu.wpi.first.wpilibj.Preferences.getDouble("Surus/AkuUstV", 7.5);
  }

  private static final double AKU_BEKLE_S = 1.5;
  private double akuK = 1.0;
  private double akuIyiBas = -1;
  private boolean akuKorumada = false;

  public boolean akuKorumadaMi() {
    return akuKorumada;
  }

  private double akuKoruma() {
    double v = edu.wpi.first.wpilibj.RobotController.getBatteryVoltage();
    double t = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
    if (v < akuAltV()) {
      if (!akuKorumada) {
        frc.sirius.KaraKutu.olay("AKU KORUMA: " + String.format("%.2f", v) + " V, yavaş mod");
      }
      akuKorumada = true;
      akuIyiBas = -1;
    } else if (akuKorumada && v > akuUstV()) {
      if (akuIyiBas < 0) {
        akuIyiBas = t;
      } else if (t - akuIyiBas > AKU_BEKLE_S) {
        akuKorumada = false;
      }
    } else if (akuKorumada) {
      akuIyiBas = -1;
    }
    double hedef = akuKorumada ? Constants.OI.SLOW_MODE_SCALE : 1.0;
    akuK += (hedef < akuK) ? 0.5 * (hedef - akuK) : 0.02 * (hedef - akuK); // inişte ~0,1 sn, çıkışta ~1 sn
    SmartDashboard.putBoolean("Surus/Aku koruma", akuKorumada);
    SmartDashboard.putNumber("Surus/Aku koruma carpani", akuK);
    return akuK;
  }

  public void drive(double xMps, double yMps, double omegaRadPs, boolean fieldRelative) {
    if (Chassis.ON_TERS) { // robotun gerçek önü modül çerçevesinin -x yönü
      xMps = -xMps;
      yMps = -yMps;
    }
    ChassisSpeeds speeds = fieldRelative
        ? ChassisSpeeds.fromFieldRelativeSpeeds(xMps, yMps, omegaRadPs, getYaw())
        : new ChassisSpeeds(xMps, yMps, omegaRadPs);
    // [SAPMA 11-25] öğrenilmiş sapma karşılığı (robot göreli gidiş yönüne göre)
    sonVx = speeds.vxMetersPerSecond;
    sonVy = speeds.vyMetersPerSecond;
    sonFF = sapmaFF(sonVx, sonVy);
    speeds = new ChassisSpeeds(sonVx, sonVy, speeds.omegaRadiansPerSecond + sonFF);
    // [AKU KORUMA 11-26] Rasi: "brownout tıkırtı yapmasın, alt sınıra gelince yavaş moda geçsin".
    double k = akuKoruma();
    speeds = new ChassisSpeeds(speeds.vxMetersPerSecond * k, speeds.vyMetersPerSecond * k,
        speeds.omegaRadiansPerSecond * Math.max(k, 0.5));
    speeds = ChassisSpeeds.discretize(speeds, 0.02);
    SwerveModuleState[] states = Chassis.KINEMATICS.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, ModuleHw.MAX_SPEED_MPS);
    for (int i = 0; i < 4; i++) {
      modules[i].setDesiredState(states[i]);
    }
  }

  /**
   * Ofset hizalaması (Test kipi): dört teker düz ileri, DİŞLİLER SAĞDA (robotta
   * görüldü, 10-25).
   */
  public void hizala() {
    double[] aci = { 0, 0, 0, 0 }; // ÖN SOL, ÖN SAĞ, ARKA SOL, ARKA SAĞ
    for (int i = 0; i < 4; i++) {
      modules[i].aciyaGit(Rotation2d.fromDegrees(aci[i]));
    }
    if (hizalaSayac++ % 25 == 0) {
      System.out.println("HIZALA " + ozet());
    }
  }

  /**
   * Tekerleri X biçiminde kilitle (hepsi merkeze çapraz, hız 0): itilince kaymaz.
   */
  public void xKilit() {
    double[] aci = { 45, -45, -45, 45 }; // ÖN SOL, ÖN SAĞ, ARKA SOL, ARKA SAĞ
    for (int i = 0; i < 4; i++) {
      modules[i].kilitle(Rotation2d.fromDegrees(aci[i]));
    }
  }

  /**
   * Ofset alma: robot DISABLE iken /home/lvuser/ofset_al dosyası belirirse
   * (uzaktan `touch`),
   * tekerlerin şu anki hâli "düz ileri" sayılır ve dört ofset kalıcı kaydedilir.
   * Hizalama: dört teker düz ileri, BÜTÜN dişliler (bevel) robotun SAĞINA baksın.
   */
  private void ofsetIstegi() {
    java.io.File f = new java.io.File("/home/lvuser/ofset_al");
    if (!edu.wpi.first.wpilibj.DriverStation.isDisabled() || !f.exists()) {
      return;
    }
    f.delete();
    StringBuilder b = new StringBuilder("OFSET KAYDEDILDI");
    for (SwerveModule m : modules) {
      b.append(String.format(" | %s=%.2f", m.getName(), m.ofsetAl()));
    }
    System.out.println(b);
  }

  /** Deneme kaydı için tek satır: her modülün hedefe göre açısı ve hızı. */
  public String ozet() {
    StringBuilder b = new StringBuilder(String.format("gyro=%.1f", getYaw().getDegrees()));
    for (SwerveModule m : modules) {
      b.append(String.format(" | %s mutlak=%.1f motor=%.1f hiz=%.2f", m.getName(),
          m.getAbsoluteAngle().getDegrees(), m.getAngle().getDegrees(),
          m.getState().speedMetersPerSecond));
    }
    return b.toString();
  }

  public void stop() {
    for (SwerveModule m : modules) {
      m.stop();
    }
  }

  public void resyncModules() {
    for (SwerveModule m : modules) {
      m.resyncSteer();
    }
  }

  public SwerveModulePosition[] getPositions() {
    SwerveModulePosition[] p = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      p[i] = modules[i].getPosition();
    }
    return p;
  }

  public Pose2d getPose() {
    return odometry.getEstimatedPosition();
  }

  /** Kamerasız konum (teker + gyro). Göreli otonom hareketleri için. */
  public Pose2d getTekerPose() {
    return tekerOdometri.getPoseMeters();
  }

  /** Limelight saha konumu (wpiblue). İlk görüşte konum doğrudan oraya atlar. */
  public void kameraKonumu(Pose2d poz, double zamanS, double ortMesafeM, int etiketSayisi) {
    if (!sahaKonumuVar) {
      odometry.resetPosition(getYaw(), getPositions(), poz);
      sahaKonumuVar = true;
      System.out.println("KONUM ilk kamera konumu: " + poz);
      return;
    }
    // Hızlı dönerken görüntü bulanık: ölçümü atla (180°/s üstü)
    if (Math.abs(gyro.getAngularVelocityZWorld().getValueAsDouble()) > 180) {
      return;
    }
    // Uzaktaysa / tek etiketse daha az güven
    double xy = 0.15 * ortMesafeM * ortMesafeM / Math.max(1, etiketSayisi);
    double rot = etiketSayisi >= 2 ? Math.toRadians(8) : Math.toRadians(30);
    odometry.addVisionMeasurement(poz, zamanS, VecBuilder.fill(xy, xy, rot));
  }

  // Güvenlik sınırı merkezi (uzaktan komutlar bu noktadan GUVENLI_R metre dışına gidemez)
  private Translation2d guvenliMerkez = new Translation2d();
  public static final double GUVENLI_R = 1.75;

  public void guvenliMerkeziBurasiYap() {
    guvenliMerkez = getPose().getTranslation();
  }

  // Antrenman alanı (saha koordinatı, mavi Hub 26 etiketinin önü): robot merkezi etiketten 2,4 m
  // (tamponlar arası ~2 m). Kamera konum verince merkez buraya sabitlenir; kod yeniden başlasa da
  // kaymaz. Potaya en fazla ETIKET_X - 1.0 m'ye kadar yaklaşılır.
  // Hub yüz ortası etiketleri: {id, x, y, yüzün baktığı yön derece} (2026-rebuilt-welded)
  private static final double[][] YUZ_ORTA = {
      {4, 11.312, 4.035, 180}, {10, 12.519, 4.035, 0}, {2, 11.915, 4.638, 90},
      {5, 11.915, 3.431, 270}, {20, 5.229, 4.035, 0}, {26, 4.022, 4.035, 180},
      {18, 4.626, 3.431, 270}, {21, 4.626, 4.638, 90}};
  // Yan etiket → aynı yüzün orta etiketi
  private static final int[][] YAN_ORTA = {{3, 4}, {9, 10}, {11, 2}, {8, 5}, {19, 20}, {25, 26},
      {24, 21}, {27, 18}};
  private static final double MERKEZ_UZAKLIK_M = 2.4; // robot merkezi ↔ etiket (tamponlar ~2 m)
  private static final double POTA_YAKIN_M = 1.0;      // robot merkezi etikete bundan yakın olamaz
  private Translation2d yuzNokta = null;  // görülen yüzün orta etiketi
  private Translation2d yuzNormal = null; // yüzden dışarı birim vektör

  /** İlk görülen etiketin yüzüne göre güvenli alan merkezini kurar. */
  public void antrenmanYuzu(int tid) {
    if (yuzNokta != null) {
      return;
    }
    int orta = tid;
    for (int[] e : YAN_ORTA) {
      if (e[0] == tid) {
        orta = e[1];
      }
    }
    for (double[] y : YUZ_ORTA) {
      if ((int) y[0] == orta) {
        yuzNokta = new Translation2d(y[1], y[2]);
        yuzNormal = new Translation2d(1, 0).rotateBy(Rotation2d.fromDegrees(y[3]));
        guvenliMerkez = yuzNokta.plus(yuzNormal.times(MERKEZ_UZAKLIK_M));
        System.out.println("GUVENLIK yüz " + orta + " merkez " + guvenliMerkez);
      }
    }
  }

  public boolean guvenliMi(Translation2d hedef) {
    return guvenliMi(hedef, GUVENLI_R);
  }

  public boolean guvenliMi(Translation2d hedef, double r) {
    if (hedef.getDistance(guvenliMerkez) > r) {
      return false;
    }
    if (yuzNokta == null) {
      return true;
    }
    // Potaya doğru (yüz normali boyunca) uzaklık en az POTA_YAKIN_M
    Translation2d d = hedef.minus(yuzNokta);
    return d.getX() * yuzNormal.getX() + d.getY() * yuzNormal.getY()
        >= POTA_YAKIN_M - Math.max(0, r - GUVENLI_R);
  }

  public Translation2d getGuvenliMerkez() {
    return guvenliMerkez;
  }

  /** Robotun saha çerçevesindeki hızı (m/s), konum kestiricisinin açısıyla. */
  public Translation2d getSahaHizi() {
    SwerveModuleState[] st = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      st[i] = modules[i].getState();
    }
    ChassisSpeeds c = Chassis.KINEMATICS.toChassisSpeeds(st);
    if (Chassis.ON_TERS) {
      c = new ChassisSpeeds(-c.vxMetersPerSecond, -c.vyMetersPerSecond, c.omegaRadiansPerSecond);
    }
    return new Translation2d(c.vxMetersPerSecond, c.vyMetersPerSecond)
        .rotateBy(getPose().getRotation());
  }

  public boolean sahaKonumuVarMi() {
    return sahaKonumuVar;
  }

  /** Robot-yönlü olarak saha çerçevesindeki hız vektörünü sür (konum kestiricisinin açısıyla). */
  public void sahaHiziylaSur(double vxSaha, double vySaha, double omega) {
    ChassisSpeeds r = ChassisSpeeds.fromFieldRelativeSpeeds(vxSaha, vySaha, omega,
        getPose().getRotation());
    drive(r.vxMetersPerSecond, r.vyMetersPerSecond, r.omegaRadiansPerSecond, false);
  }

  @Override
  public void periodic() {
    // 11-26: sürüş kipi her zaman SmartDashboard'da (disabled iken de)
    SmartDashboard.putString("Surus/Surus kipi", frc.sirius.Ayar.sahaYonlu() ? "SAHA yonlu" : "ROBOT yonlu");
    if (sapmaKirli && edu.wpi.first.wpilibj.DriverStation.isDisabled()) { // [SAPMA 11-25] öğrenileni sakla
      for (int i = 0; i < SAPMA_DILIM; i++) {
        edu.wpi.first.wpilibj.Preferences.setDouble("Sapma/K" + i, sapmaK[i]);
      }
      sapmaKirli = false;
    }
    SmartDashboard.putNumberArray("Sapma/K", sapmaK);
    SmartDashboard.putNumber("Sapma/FF", sonFF);
    odometry.update(getYaw(), getPositions());
    tekerOdometri.update(getYaw(), getPositions());
    frc.sirius.KaraKutu.sayi("Konum/X", getPose().getX());
    frc.sirius.KaraKutu.sayi("Konum/Y", getPose().getY());
    frc.sirius.KaraKutu.sayi("Konum/Derece", getPose().getRotation().getDegrees());
    frc.sirius.KaraKutu.sayi("Konum/Hiz", getSahaHizi().getNorm());
    saha.setRobotPose(getPose());
    ofsetIstegi();
    double g = getYaw().getDegrees();
    if (edu.wpi.first.wpilibj.DriverStation.isDisabled() && Math.abs(g - sonYazilanGyro) > 10) { // gyro yön denetimi:
                                                                                                 // elle çevirince kayda
                                                                                                 // düşer
      System.out.println(String.format("GYRO %.1f derece (sola çevirince ARTMALI)", g));
      sonYazilanGyro = g;
    }
    SmartDashboard.putNumber("Gyro derece", getYaw().getDegrees());
    for (SwerveModule m : modules) {
      // Ofset ayarı için: tekerler düz ileri bakarken bu değeri Constants'a yaz.
      SmartDashboard.putNumber(m.getName() + "/Ham CANcoder derece",
          Units.radiansToDegrees(m.getRawAbsoluteRad()));
      SmartDashboard.putNumber(m.getName() + "/Mutlak derece", m.getAbsoluteAngle().getDegrees());
      SmartDashboard.putNumber(m.getName() + "/Motor derece", m.getAngle().getDegrees());
      SmartDashboard.putNumber(m.getName() + "/Hiz mps", m.getState().speedMetersPerSecond);
      SmartDashboard.putNumber(m.getName() + "/Hedef hiz", m.getHedefHiz());
      SmartDashboard.putNumber(m.getName() + "/Hedef aci", m.getHedefAci());
      m.pidGuncelle();
    }
  }
}
