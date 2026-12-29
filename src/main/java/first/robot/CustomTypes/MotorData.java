package first.robot.CustomTypes;

import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkExtendedConfig;

public class MotorData {
    private int ID;
    private int FREE_LIMIT;
    private int STALL_LIMIT;
    private PID pid;
    private CANPort canBus;

    public MotorData(CANPort canBus,int ID, int FREE_LIMIT, int STALL_LIMIT, PID pid) {
        this.canBus = canBus;
        this.ID = ID;
        this.FREE_LIMIT = FREE_LIMIT;
        this.STALL_LIMIT = STALL_LIMIT;
        this.pid = pid;
    }

    public int getID() {return ID;}
    public int getFreeLimit() {return FREE_LIMIT;}
    public int getStallLimit() {return STALL_LIMIT;}
    public PID getPID() {return pid;}
    public CANPort getCANBus() {return canBus;}

    public void setID(int id) {this.ID = id;}
    public void setStallLimit(int stallLimit) {this.STALL_LIMIT = stallLimit;}
    public void setFreeLimit(int freeLimit) {this.FREE_LIMIT = freeLimit;}
    public void setPID(PID pid) {this.pid = pid;}
    public void setCANBus(CANPort canBus) {this.canBus = canBus;}

    /** Current limit + idle mode only (used for followers). */
    public <C extends SparkExtendedConfig> C applyBaseTo(C config) {
        config.smartCurrentLimit(STALL_LIMIT, FREE_LIMIT);
        config.idleMode(IdleMode.kBrake);
        return config;
    }

    /** Everything a leader / standalone motor needs: limits, idle mode, and gains. */
    public <C extends SparkExtendedConfig> C applyTo(C config) {
        applyBaseTo(config);
        pid.applyTo(config);
        return config;
    }
}