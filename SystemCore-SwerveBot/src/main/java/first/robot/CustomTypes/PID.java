package first.robot.CustomTypes;

import org.wpilib.telemetry.TelemetryTable;

import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.FeedForwardConfig;
import com.revrobotics.spark.config.SparkBaseConfig;


import first.robot.RobotLog;




/**
 * Holds closed loop gains ONLY (current limits / idle mode live in MotorData).
 *
 * Live tuning usage (in a subsystem):
 *   constructor:  MY_PID.tunable("Drive", leftLeaderMotor, rightLeaderMotor);
 *   periodic():   MY_PID.updateLive();
 * Then in Test mode, edit  Tuning/Drive/P  etc. on the dashboard.
 */
public class PID {
    

    public double p, i, d, kS, kV, kA, kG, iz;
    // build constructors for all combinations of parameters, with defaults for the rest
    public PID() {this(0,0,0,0);}
    public PID(double p, double i, double d) {this(p,i,d,0);}
    public PID(double p, double i, double d, double kS) {this.p=p; this.i=i; this.d=d; this.kS=kS;}
    public PID(double p, double i, double d, double iz, double kS) {this.p=p; this.i=i; this.d=d; this.iz=iz; this.kS=kS;}
    public PID(double p, double i, double d, double kS, double kV, double kA, double kG) {this.p=p; this.i=i; this.d=d; this.kS=kS; this.kV=kV; this.kA=kA; this.kG=kG;}
    /** copy from other pid */
    public PID(PID c) {this.p=c.p; this.i=c.i; this.d=c.d; this.kS=c.kS; this.kV=c.kV; this.kA=c.kA; this.kG=c.kG; this.iz=c.iz;}

    /** Writes these gains into a config. Does not touch any motor.
     * @param sc the config to apply the gains to
     * @return the config with the gains applied
     */
    public <C extends SparkBaseConfig> C applyTo(C sc) {
        ClosedLoopConfig c = new ClosedLoopConfig();
        c.pid(p, i, d);
        c.iZone(iz);

        FeedForwardConfig fc = new FeedForwardConfig();
        fc.kS(kS);
        fc.kV(kV);
        fc.kA(kA);
        fc.kG(kG);
        c.feedForward.apply(fc);

        sc.apply(c);
        return sc;
    }
}