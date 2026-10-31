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
  private static final double KP_ROT = 4.0;       // (rad/s) / rad
  private static final double IVME = 2.5;         // m/s²
  private static final double TOL_M = 0.05;
  private static final double TOL_DEG = 3.0;
  private static final double MAX_OMEGA = 3.0;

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

  public OtoGit(SwerveSubsystem swerve, DoubleSupplier ileri, DoubleSupplier yan,
      DoubleSupplier aciDeg, DoubleSupplier maxHiz) {
    this.swerve = swerve;
    this.ileri = ileri;
    this.yan = yan;
    this.aciDeg = aciDeg;
    this.maxHiz = maxHiz;
    addRequirements(swerve);
  }

  @Override
  public void initialize() {
    Pose2d bas = swerve.getPose();
    hedef = mutlak
        ? new Pose2d(ileri.getAsDouble(), yan.getAsDouble(), Rotation2d.fromDegrees(aciDeg.getAsDouble()))
        : bas.transformBy(new Transform2d(
        new Translation2d(ileri.getAsDouble(), yan.getAsDouble()),
        Rotation2d.fromDegrees(aciDeg.getAsDouble())));
    sonHiz = 0;
    System.out.println(String.format("OTO git bas=%s hedef=%s", bas, hedef));
  }

  private Translation2d farkXY() {
    return hedef.getTranslation().minus(swerve.getPose().getTranslation());
  }

  private double farkRot() {
    return MathUtil.angleModulus(
        hedef.getRotation().getRadians() - swerve.getPose().getRotation().getRadians());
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
    double omega = MathUtil.clamp(KP_ROT * farkRot(), -MAX_OMEGA, MAX_OMEGA);
    // Konum kestiricisinin çerçevesinde (kamera düzeltmesi dahil)
    swerve.sahaHiziylaSur(vx, vy, omega);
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
    System.out.println("OTO git bitti " + (interrupted ? "(süre)" : "") + " poz=" + swerve.getPose());
  }
}
