package frc.sirius;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
  private final RobotContainer container;
  private Command autonomousCommand;

  public Robot() {
    Ayar.eskiyiTasi();
    container = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    container.uzakKontrol();
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {
    container.stopDrive();
  }

  @Override
  public void autonomousInit() {
    container.resyncModules();
    // Shuffleboard'daki "Otonom" listesinden seçileni başlat
    autonomousCommand = container.getAutonomousCommand();
    if (autonomousCommand != null) {
      autonomousCommand.schedule();
    }
  }

  @Override
  public void teleopInit() {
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