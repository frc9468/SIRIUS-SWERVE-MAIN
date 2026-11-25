package frc.sirius.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.sirius.subsystems.SwerveSubsystem;
import java.util.function.DoubleSupplier;

/**
 * Otonom: başladığı yere göre (robot yönlü) ileri/yan metre kadar git ve verilen açıya dön.
 * Odometri ile kapalı döngü: hız hedefe yaklaştıkça yumuşakça azalır, ivme sınırlı.
 * ileri: + robotun önüne, yan: + robotun soluna, aci: + sola (saat yönü tersi) derece.
 */
public class OtoGit extends Command {
  private static final double KP_XY = 2.5;        // (m/s) / m
  private static final double KP_ROT = 2.0;       // (rad/s) / rad — 10-31: 4.0 salındı
  private static final double IVME = 2.5;         // m/s²
  private static final double TOL_M = 0.015;
  private static final double MIN_HIZ = 0.12;       // sürtünmeyi aşsın, hedefin dibinde takılmasın
  private static final double MIN_OMEGA = 0.25;
  private static final double TOL_DEG = 1.0;
  private static final double MAX_OMEGA = 1.8;
  private static final double DONUS_IVME = 5.0;   // rad/s² (hem hızlanma hem yavaşlama)

  private final SwerveSubsystem swerve;
  private final DoubleSupplier ileri;
  private final DoubleSupplier yan;
  private final DoubleSupplier aciDeg;
  private final DoubleSupplier maxHiz;
  private Pose2d hedef;
  private boolean mutlak = false;

  /** Sahada mutlak hedefe git (wpiblue metre/derece). */
  public static OtoGit sahaya(SwerveSubsystem swerve, double x, double y, double aciDeg,
      double maxHiz) {
    OtoGit g = new OtoGit(swerve, () -> x, () -> y, () -> aciDeg, () -> maxHiz);
    g.mutlak = true;
    return g;
  }
  private double sonHiz = 0;
  private final edu.wpi.first.math.filter.SlewRateLimiter omegaSinir =
      new edu.wpi.first.math.filter.SlewRateLimiter(DONUS_IVME);

  public OtoGit(SwerveSubsystem swerve, DoubleSupplier ileri, DoubleSupplier yan,
      DoubleSupplier aciDeg, DoubleSupplier maxHiz) {
    this.swerve = swerve;
    this.ileri = ileri;
    this.yan = yan;
    this.aciDeg = aciDeg;
    this.maxHiz = maxHiz;
    addRequirements(swerve);
  }

  /** Göreli harekette kamerasız konum (zıplamaz), sahaya gitmede kameralı konum. */
  private Pose2d poz() {
    return mutlak ? swerve.getPose() : swerve.getTekerPose();
  }

  @Override
  public void initialize() {
    Pose2d bas = poz();
    hedef = mutlak
        ? new Pose2d(ileri.getAsDouble(), yan.getAsDouble(), Rotation2d.fromDegrees(aciDeg.getAsDouble()))
        : bas.transformBy(new Transform2d(
        new Translation2d(ileri.getAsDouble(), yan.getAsDouble()),
        Rotation2d.fromDegrees(aciDeg.getAsDouble())));
    sonHiz = 0;
    omegaSinir.reset(0);
    System.out.println(String.format("OTO git bas=%s hedef=%s", bas, hedef));
  }

  private Translation2d farkXY() {
    return hedef.getTranslation().minus(poz().getTranslation());
  }

  private double farkRot() {
    return MathUtil.angleModulus(
        hedef.getRotation().getRadians() - poz().getRotation().getRadians());
  }

  @Override
  public void execute() {
    Translation2d f = farkXY();
    double mesafe = f.getNorm();
    double hiz = Math.min(maxHiz.getAsDouble(), KP_XY * mesafe);
    // Hızlanmayı sınırla (yavaşlama serbest: P zaten yumuşak yavaşlatır)
    hiz = Math.min(hiz, sonHiz + IVME * 0.02);
    sonHiz = hiz;
    double vx = 0;
    double vy = 0;
    if (mesafe > 1e-3) {
      vx = f.getX() / mesafe * hiz;
      vy = f.getY() / mesafe * hiz;
    }
    if (mesafe > TOL_M && hiz < MIN_HIZ && sonHiz >= MIN_HIZ * 0.5) {
      hiz = MIN_HIZ;
    }
    if (mesafe > 1e-3) {
      vx = f.getX() / mesafe * hiz;
      vy = f.getY() / mesafe * hiz;
    }
    double rotHata = farkRot();
    double omega = MathUtil.clamp(KP_ROT * rotHata, -MAX_OMEGA, MAX_OMEGA);
    if (Math.abs(Math.toDegrees(rotHata)) > TOL_DEG && Math.abs(omega) < MIN_OMEGA) {
      omega = Math.copySign(MIN_OMEGA, rotHata);
    } else if (Math.abs(Math.toDegrees(rotHata)) <= TOL_DEG) {
      omega = 0;
    }
    // Yavaşlama da sınırlı ama hedefe yetişecek kadar: v² = 2·a·kalan
    double frenOmega = Math.sqrt(2 * DONUS_IVME * 0.8 * Math.abs(rotHata));
    omega = MathUtil.clamp(omega, -frenOmega - 0.05, frenOmega + 0.05);
    omega = omegaSinir.calculate(omega);
    if (Math.abs(Math.toDegrees(rotHata)) < 5.0 && hiz > 0.15) {
      swerve.sapmaDuzeltmeBildir(omega); // [SAPMA 11-25] yön sabitken düzeltme = kalan sapma
    }
    // Konum kestiricisinin çerçevesinde (kamera düzeltmesi dahil)
    if (mutlak) {
      swerve.sahaHiziylaSur(vx, vy, omega);
    } else {
      // Teker çerçevesinden robot çerçevesine (kameralı konumun yönü burada kullanılmaz)
      edu.wpi.first.math.kinematics.ChassisSpeeds r =
          edu.wpi.first.math.kinematics.ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega,
              poz().getRotation());
      swerve.drive(r.vxMetersPerSecond, r.vyMetersPerSecond, r.omegaRadiansPerSecond, false);
    }
    SmartDashboard.putNumber("Oto/Kalan m", mesafe);
    SmartDashboard.putNumber("Oto/Kalan derece", Math.toDegrees(farkRot()));
  }

  @Override
  public boolean isFinished() {
    return farkXY().getNorm() < TOL_M && Math.abs(Math.toDegrees(farkRot())) < TOL_DEG;
  }

  @Override
  public void end(boolean interrupted) {
    swerve.stop();
    System.out.println("OTO git bitti " + (interrupted ? "(süre)" : "") + " teker=" + poz()
        + " saha=" + swerve.getPose());
    frc.sirius.KaraKutu.olay("OTO git bitti" + (interrupted ? " (sure)" : "") + " teker=" + poz());
  }
}
