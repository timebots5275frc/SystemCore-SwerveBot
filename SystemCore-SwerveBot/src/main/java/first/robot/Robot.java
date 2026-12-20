// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.framework.OpModeRobot;


/**
 * The methods in this class are called automatically as described in the OpModeRobot documentation.
 * OpMode classes anywhere in the package (or sub-packages) where this class is located are
 * automatically registered to display in the Driver Station. If you change the name of this class
 * or the package after creating this project, you must also update the Main.java file in the
 * project.
 */
public class Robot extends OpModeRobot {

  private final Scheduler scheduler = Scheduler.getDefault();

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    RobotLog.start();
    
  }

  /** This function is called exactly once when the DS first connects. */
  @Override
  public void driverStationConnected() {}

  /**
   * This function is called periodically anytime when no opmode is selected, including when the
   * Driver Station is disconnected.
   */
  @Override
  public void nonePeriodic() {}

  @Override
  public void robotPeriodic() {
       final long loopStart = System.nanoTime();

        /*
         * Runs everything: reads the buttons, runs each scheduled command for one step, and
         * calls every periodic that a mechanism registered (which is where their logging is).
         */
        scheduler.run();

        /* LOGGING: robot-wide numbers, last, so the loop time covers the whole loop's work */
        RobotLog.periodic((System.nanoTime() - loopStart) / 1e6);      // nanoseconds -> milliseconds
  }
}
