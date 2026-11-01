package frc.sirius;

import edu.wpi.first.util.datalog.DoubleLogEntry;
import edu.wpi.first.util.datalog.StringLogEntry;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.HashMap;
import java.util.Map;

/**
 * Kara kutu: maç boyunca her şeyi robotun içine (/home/lvuser/logs/*.wpilog, USB bellek takılıysa
 * oraya) zaman damgalı yazar. Shuffleboard'daki tüm değerler (atış rpm, mesafe, Limelight, modüller),
 * Driver Station (mod, joystick, maç süresi) ve buradaki ek değerler (motor akımları, akü, konum,
 * komut başlangıç/bitişleri) kaydedilir. Maç sonrası çekilip incelenir.
 * Kayıt hiçbir koşulda robot kodunu durdurmamalı: her şey try/catch içinde.
 */
public final class KaraKutu {
  private static final Map<String, DoubleLogEntry> sayilar = new HashMap<>();
  private static StringLogEntry olaylar;
  private static boolean acik = false;

  private KaraKutu() {}

  public static void baslat() {
    try {
      DataLogManager.start();
      // Tüm NT yerine seçili tablolar: Limelight'ın 6 ayrı konum dizisi ve Shuffleboard iç kayıtları
      // dosyayı dakikada MB'larca şişiriyordu.
      DataLogManager.logNetworkTables(false);
      edu.wpi.first.networktables.NetworkTableInstance nt =
          edu.wpi.first.networktables.NetworkTableInstance.getDefault();
      for (String onek : new String[] {"/SmartDashboard/", "/Preferences/", "/FMSInfo/", "/Uzak/",
          "/limelight/botpose_wpiblue", "/limelight/tv", "/limelight/tx", "/limelight/tid",
          "/limelight/tl", "/limelight/cl"}) {
        nt.startEntryDataLog(DataLogManager.getLog(), onek, "NT:" + onek);
      }
      DriverStation.startDataLog(DataLogManager.getLog(), true);
      olaylar = new StringLogEntry(DataLogManager.getLog(), "/KaraKutu/Olay");
      CommandScheduler cs = CommandScheduler.getInstance();
      cs.onCommandInitialize(c -> olay("BASLADI " + c.getName()));
      cs.onCommandFinish(c -> olay("BITTI " + c.getName()));
      cs.onCommandInterrupt(c -> olay("KESILDI " + c.getName()));
      acik = true;
    } catch (Throwable t) {
      System.out.println("KaraKutu baslatilamadi: " + t);
    }
    try {
      // Phoenix kendi kaydını (hoot) her açılışta yazıyor ve diski dolduruyordu (11-01: %98).
      // Bizim kayıt zaten her şeyi tutuyor.
      com.ctre.phoenix6.SignalLogger.enableAutoLogging(false);
      com.ctre.phoenix6.SignalLogger.stop();
    } catch (Throwable t) {
      // önemli değil
    }
  }

  /** Sayısal bir değeri kaydet (aynı ad her döngüde çağrılabilir). */
  public static void sayi(String ad, double deger) {
    if (!acik) {
      return;
    }
    try {
      DoubleLogEntry e = sayilar.get(ad);
      if (e == null) {
        e = new DoubleLogEntry(DataLogManager.getLog(), "/KaraKutu/" + ad);
        sayilar.put(ad, e);
      }
      e.append(deger);
    } catch (Throwable t) {
      acik = false;
    }
  }

  /** Bir olay (komut başladı, top atıldı, kip değişti...). */
  public static void olay(String metin) {
    if (!acik || olaylar == null) {
      return;
    }
    try {
      olaylar.append(metin);
    } catch (Throwable t) {
      acik = false;
    }
  }

  /** Robot.robotPeriodic'ten her döngü. */
  public static void periyodik() {
    if (!acik) {
      return;
    }
    try {
      sayi("Aku V", RobotController.getBatteryVoltage());
      sayi("Brownout", RobotController.isBrownedOut() ? 1 : 0);
      sayi("CAN kullanim", RobotController.getCANStatus().percentBusUtilization);
      sayi("Mac suresi", DriverStation.getMatchTime());
    } catch (Throwable t) {
      // geç
    }
  }
}
