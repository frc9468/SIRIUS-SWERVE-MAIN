package frc.sirius;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
  private final RobotContainer container;
  private Command autonomousCommand;

  public Robot() {
    KaraKutu.baslat(); // maç kaydı: her şey /home/lvuser/logs/*.wpilog'a
    // Brownout eşiği 6,75 → 5,5 V (11-26 Rasi: "en düşüğe"). roboRIO 2 ~4,5 V'ta, radyo güç modülü 5 V civarında yeniden başlar; pay
    // bırakıldı. Asıl koruma SwerveSubsystem.drive içindeki akü koruması: voltaj düşünce robot yavaş moda iner.
    try {
      edu.wpi.first.wpilibj.RobotController.setBrownoutVoltage(5.5);
    } catch (Throwable t) {
      System.out.println("Brownout esigi ayarlanamadi (roboRIO 1?): " + t);
    }
    Ayar.eskiyiTasi();
    container = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    container.uzakKontrol();
    CommandScheduler.getInstance().run();
    container.gostergeler();
    KaraKutu.periyodik();
  }

  @Override
  public void disabledInit() {
    KaraKutu.olay("DISABLED");
    container.stopDrive();
  }

  @Override
  public void autonomousInit() {
    KaraKutu.olay("OTONOM");
    container.resyncModules();
    // Shuffleboard'daki "Otonom" listesinden seçileni başlat
    autonomousCommand = container.getAutonomousCommand();
    if (autonomousCommand != null) {
      autonomousCommand.schedule();
    }
  }

  @Override
  public void teleopInit() {
    KaraKutu.olay("TELEOP");
    // Otonom hâlâ çalışıyorsa bitir (cancelAll hepsini iptal eder)
    CommandScheduler.getInstance().cancelAll();
    // Dönüş motorlarının göreli enkoderini mutlak enkoderden (CANcoder) yeniden al.
    container.resyncModules();
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
    container.resyncModules();
  }

  /** Test kipi = ofset hizalaması: tekerler düz ileri döner, robot sürmez. */
  @Override
  public void testPeriodic() {
    container.hizala();
  }
}