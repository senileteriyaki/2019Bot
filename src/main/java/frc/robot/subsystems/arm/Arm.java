package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase;

public class Arm extends SubsystemBase<Arm.Command>{
    
    public enum Command {
        DISABLED,
        IDLE,
        HOMING,
        GO_TO_ANGLE,
        MANUAL
    }

    public enum TravelSubstate {
        MOVING,
        HOLDING
    }

    private static Arm instance;
    private final Motor shoulderMotor;
    private final Motor wristMotor;
    private final MotorConfig shoulderConfig;
    private final MotorConfig wristConfig;

    private double wristTarget_deg = WRIST_STOW;
    private double shoulderTarget_deg = SHOULDER_STOW;
    private double targetVolts = IDLE_VOLTS;

    //private final Arm2d measured2d = new Arm2d(scope() + "/Measured2d", VISUAL_LENGTH_m,
            new Color8Bit(MEASURED_COLOR_RED, MEASURED_COLOR_GREEN, MEASURED_COLOR_BLUE));
    //private final Arm2d setpoint2d = new Arm2d(scope() + "/Setpoint2d", VISUAL_LENGTH_m,
            new Color8Bit(SETPOINT_COLOR_RED, SETPOINT_COLOR_GREEN, SETPOINT_COLOR_BLUE));

    public static Arm getInstance() {
        if (instance == null) {
            instance = new Arm();
            System.out.println("Arm initialized.");
        }
        return instance;
    }

    private Arm() {
        super("Arm");

        MotorConfig shoulderConfig = new MotorConfig(SHOULDER_MOTOR_ID)
                .withCanbus(CANBUS)
                .withInverted(SHOULDER_INVERTED)
                .withBrake(BRAKE)
                .withSupplyCurrentLimit(SUPPLY_CURRENT_LIMIT_A)
                .withSensorToMechanismRatio(SHOULDER_GEAR_RATIO)
                .withMeasurementUnit(MotorConfig.MeasurementUnit.ROTATIONS)
                .withFFGains(SHOULDER_kS, SHOULDER_kV, SHOULDER_kA, SHOULDER_kG)
                .withPIDGains(SHOULDER_kP, SHOULDER_kI, SHOULDER_kD, SHOULDER_GRAVITY)
                .withMotionMagic(
                        SHOULDER_MM_CRUISE_VELOCITY_RPS,
                        SHOULDER_MM_ACCELERATION_RPS2,
                        SHOULDER_MM_JERK_RPS3)
                .withSim(SHOULDER_SIM_MOTOR, SHOULDER_GEAR_RATIO, SHOULDER_SIM_MOI);

        MotorConfig wristConfig = new MotorConfig(WRIST_MOTOR_ID)
                .withCanbus(CANBUS)
                .withInverted(WRIST_INVERTED)
                .withBrake(BRAKE)
                .withSupplyCurrentLimit(SUPPLY_CURRENT_LIMIT_A)
                .withSensorToMechanismRatio(WRIST_GEAR_RATIO)
                .withMeasurementUnit(MotorConfig.MeasurementUnit.ROTATIONS)
                .withFFGains(WRIST_kS, WRIST_kV, WRIST_kA, WRIST_kG)
                .withPIDGains(WRIST_kP, WRIST_kI, WRIST_kD, WRIST_GRAVITY)
                .withMotionMagic(
                        WRIST_MM_CRUISE_VELOCITY_RPS,
                        WRIST_MM_ACCELERATION_RPS2,
                        WRIST_MM_JERK_RPS3)
                .withSim(WRIST_SIM_MOTOR, WRIST_GEAR_RATIO, WRIST_SIM_MOI);

        shoulderMotor = new Motor("shoulderMotor", scope(), shoulderConfig);
        wristMotor = new Motor("wristMotor", scope(), wristConfig);

        setCommand(Command.IDLE);
    }

    @Override
    public void inputPeriodic() {
        shoulderMotor.readInputs();
        wristMotor.readInputs();
    }

    @Override
    public void handle() {
        switch(getCommand()) {
            case DISABLED:
                wristMotor.stop();
                shoulderMotor.stop();
                break;

            case IDLE:
                wristMotor.setVoltage(IDLE_VOLTS);
                shoulderMotor.setVoltage(IDLE_VOLTS);
                break;

            case HOMING:
                
                break;

            case GO_TO_ANGLE:
                if (firstLoop()) {
                    setSubstate(TravelSubstate.MOVING);
                }
                switch((TravelSubstate)getSubstate()) {
                    case MOVING:
                        if (atTargetAngle(ANGLE_TOLERANCE_deg)) {
                            setSubstate(TravelSubstate.HOLDING);
                        }
                        armDrivingMotor_2.setMotionMagic(targetAngle_deg);
                        break;
                    case HOLDING:
                        if (!atTargetAngle(ANGLE_TOLERANCE_deg)) {
                            setSubstate(TravelSubstate.MOVING);
                        }
                        armDrivingMotor_2.setMotionMagic(targetAngle_deg);
                        break;
                }
                break;

            case MANUAL:
                armDrivingMotor_2.setVoltage(targetVolts);
                break;
        }
    }

    @Override
    public void outputPeriodic() {
        measured2d.setAngle(getCurrentAngle());
        setpoint2d.setAngle(targetAngle_deg);
        measured2d.periodic();
        setpoint2d.periodic();

        Logger.recordOutput(scope() + "/Angle_deg", getCurrentAngle());
        Logger.recordOutput(scope() + "/TargetAngle_deg", targetAngle_deg);
    }

    public boolean atTargetAngle(double tol) {
        return Math.abs(getCurrentAngle() - targetAngle_deg) < tol;
    }

    public double getCurrentAngle() {
        return armDrivingMotor_2.getPosition();
    }   

    public void setTargetAngle(double angle_deg) {
        this.targetAngle_deg = angle_deg;
    }

    public void setTargetVolts(double volts) {
        this.targetVolts = volts;
    }

    public void goToVoltsManual(double volts) {
        setTargetVolts(volts);
        setCommand(Command.MANUAL);
    }

    public void goToAngle(double angle_deg) {
        setTargetAngle(angle_deg);
        setCommand(Command.GO_TO_ANGLE);
    }
}
