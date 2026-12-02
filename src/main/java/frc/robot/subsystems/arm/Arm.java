package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.util.Color8Bit;

import frc.robot.Robot;
import frc.robot.devices.motor.Motor;
import frc.robot.devices.motor.MotorConfig;
import frc.robot.subsystems.SubsystemBase;
import frc.robot.util.Util;

import org.littletonrobotics.junction.Logger;

/**
 * Controls the shoulder and wrist revolute joints as one arm subsystem.
 *
 * The mechanism's public position interface is in radians. Internally, each
 * Motor is configured to report mechanism rotations using its configured gear
 * ratio. The binder describes absolute SRX magnetic encoders; this implementation
 * uses the Motor device's integrated Talon FX feedback, so the sensors must be
 * zeroed to a known physical pose with zeroSensorsToAngles() before closed-loop
 * positioning is enabled on real hardware.
 */
public class Arm extends SubsystemBase<Arm.Command> {

    public enum Command {
        DISABLED,
        IDLE,
        GO_TO_ANGLES,
        MANUAL
    }

    private enum Travel {
        MOVING,
        HOLDING
    }

    private static Arm instance;

    private final Motor shoulderMotor;
    private final Motor wristMotor;

    private final Arm2d measured2d = new Arm2d("Arm/Measured2d", new Color8Bit(200, 0, 0));
    private final Arm2d setpoint2d = new Arm2d("Arm/Setpoint2d", new Color8Bit(100, 100, 100));

    private double targetShoulderAngle_rad = 0.0;
    private double targetWristAngle_rad = 0.0;
    private double shoulderVoltsTarget = 0.0;
    private double wristVoltsTarget = 0.0;
    private boolean zeroed = false;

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

        shoulderMotor = new Motor("Arm/ShoulderMotor", shoulderConfig);
        wristMotor = new Motor("Arm/WristMotor", wristConfig);

        setCommand(Command.IDLE);
    }

    @Override
    protected void inputPeriodic() {
        shoulderMotor.readInputs();
        wristMotor.readInputs();
    }

    @Override
    protected void handle() {
        switch (getCommand()) {
            case DISABLED:
                shoulderMotor.stop();
                wristMotor.stop();
                break;

            case IDLE:
                if (firstLoop()) {
                    targetShoulderAngle_rad = getShoulderAngleRad();
                    targetWristAngle_rad = getWristAngleRad();
                }
                setShoulderMotionMagic(targetShoulderAngle_rad);
                setWristMotionMagic(targetWristAngle_rad);
                break;

            case GO_TO_ANGLES:
                // The binder uses absolute SRX magnetic encoders. Since this version
                // uses integrated Talon FX feedback, require an explicit zero pose on
                // real hardware before allowing closed-loop moves.
                if (!isZeroed()) {
                    shoulderMotor.stop();
                    wristMotor.stop();
                    break;
                }

                if (firstLoop()) {
                    setSubstate(Travel.MOVING);
                }
                switch ((Travel) getSubstate()) {
                    case MOVING:
                        setShoulderMotionMagic(targetShoulderAngle_rad);
                        setWristMotionMagic(targetWristAngle_rad);
                        if (atTarget()) {
                            setSubstate(Travel.HOLDING);
                        }
                        break;

                    case HOLDING:
                        setShoulderMotionMagic(targetShoulderAngle_rad);
                        setWristMotionMagic(targetWristAngle_rad);
                        if (!atTarget()) {
                            setSubstate(Travel.MOVING);
                        }
                        break;
                }
                break;

            case MANUAL:
                shoulderMotor.setVoltage(limitManualVoltage(
                        shoulderVoltsTarget,
                        getShoulderAngleRad(),
                        SHOULDER_MIN_ANGLE_RAD,
                        SHOULDER_MAX_ANGLE_RAD));
                wristMotor.setVoltage(limitManualVoltage(
                        wristVoltsTarget,
                        getWristAngleRad(),
                        WRIST_MIN_ANGLE_RAD,
                        WRIST_MAX_ANGLE_RAD));
                break;
        }
    }

    @Override
    protected void outputPeriodic() {
        measured2d.setAngles(getShoulderAngleRad(), getWristAngleRad());
        setpoint2d.setAngles(targetShoulderAngle_rad, targetWristAngle_rad);
        measured2d.periodic();
        setpoint2d.periodic();

        Logger.recordOutput("Arm/ShoulderAngle_rad", getShoulderAngleRad());
        Logger.recordOutput("Arm/WristAngle_rad", getWristAngleRad());
        Logger.recordOutput("Arm/ShoulderVelocity_radps", getShoulderVelocityRadPerSec());
        Logger.recordOutput("Arm/WristVelocity_radps", getWristVelocityRadPerSec());
        Logger.recordOutput("Arm/TargetShoulderAngle_rad", targetShoulderAngle_rad);
        Logger.recordOutput("Arm/TargetWristAngle_rad", targetWristAngle_rad);
        Logger.recordOutput("Arm/Zeroed", isZeroed());
        Logger.recordOutput("Arm/AtTarget", atTarget());
    }

    // -------------------------------------------------------------------------
    // Public commands
    // -------------------------------------------------------------------------

    public void idle() {
        setCommand(Command.IDLE);
    }

    public void disable() {
        setCommand(Command.DISABLED);
    }

    /**
     * Request a shoulder and wrist target. Angles are radians; wrist angle is
     * relative to the shoulder link (the convention used by Arm2d).
     */
    public void trackToAngles(double shoulderAngle_rad, double wristAngle_rad) {
        targetShoulderAngle_rad = MathUtil.clamp(
                shoulderAngle_rad, SHOULDER_MIN_ANGLE_RAD, SHOULDER_MAX_ANGLE_RAD);
        targetWristAngle_rad = MathUtil.clamp(
                wristAngle_rad, WRIST_MIN_ANGLE_RAD, WRIST_MAX_ANGLE_RAD);
        setCommand(Command.GO_TO_ANGLES);
    }

    /** Apply open-loop voltage to both joints; voltages are clamped to the safe starting range. */
    public void manual(double shoulderVolts, double wristVolts) {
        shoulderVoltsTarget = MathUtil.clamp(shoulderVolts, -MAX_MANUAL_VOLTS, MAX_MANUAL_VOLTS);
        wristVoltsTarget = MathUtil.clamp(wristVolts, -MAX_MANUAL_VOLTS, MAX_MANUAL_VOLTS);
        setCommand(Command.MANUAL);
    }

    /**
     * Calibrate the integrated motor sensors while the mechanism is physically
     * placed at a known pose. This is the software substitute for the absolute
     * SRX magnetic encoders described in the Team 254 binder.
     *
     * @param shoulderAngle_rad known shoulder angle in radians
     * @param wristAngle_rad known wrist angle in radians, relative to the shoulder
     */
    public void zeroSensorsToAngles(double shoulderAngle_rad, double wristAngle_rad) {
        double shoulderClamped = MathUtil.clamp(
                shoulderAngle_rad, SHOULDER_MIN_ANGLE_RAD, SHOULDER_MAX_ANGLE_RAD);
        double wristClamped = MathUtil.clamp(
                wristAngle_rad, WRIST_MIN_ANGLE_RAD, WRIST_MAX_ANGLE_RAD);

        shoulderMotor.zeroPosition(radiansToMechanismRotations(shoulderClamped));
        wristMotor.zeroPosition(radiansToMechanismRotations(wristClamped));

        targetShoulderAngle_rad = shoulderClamped;
        targetWristAngle_rad = wristClamped;
        zeroed = true;
    }

    // -------------------------------------------------------------------------
    // Measurements and helpers
    // -------------------------------------------------------------------------

    public double getShoulderAngleRad() {
        return mechanismRotationsToRadians(shoulderMotor.getPosition());
    }

    public double getWristAngleRad() {
        return mechanismRotationsToRadians(wristMotor.getPosition());
    }

    public double getShoulderVelocityRadPerSec() {
        return mechanismRotationsToRadians(shoulderMotor.getVelocity());
    }

    public double getWristVelocityRadPerSec() {
        return mechanismRotationsToRadians(wristMotor.getVelocity());
    }

    public double getTargetShoulderAngleRad() {
        return targetShoulderAngle_rad;
    }

    public double getTargetWristAngleRad() {
        return targetWristAngle_rad;
    }

    public boolean atTarget() {
        return Util.inRange(
                        targetShoulderAngle_rad - getShoulderAngleRad(),
                        SHOULDER_TOLERANCE_RAD)
                && Util.inRange(
                        targetWristAngle_rad - getWristAngleRad(),
                        WRIST_TOLERANCE_RAD);
    }

    public boolean isZeroed() {
        return zeroed || Robot.isSimulation();
    }

    private void setShoulderMotionMagic(double angle_rad) {
        shoulderMotor.setMotionMagic(radiansToMechanismRotations(angle_rad));
    }

    private void setWristMotionMagic(double angle_rad) {
        wristMotor.setMotionMagic(radiansToMechanismRotations(angle_rad));
    }

    private static double radiansToMechanismRotations(double angle_rad) {
        return angle_rad / TWO_PI;
    }

    private static double mechanismRotationsToRadians(double rotations) {
        return rotations * TWO_PI;
    }

    private static double limitManualVoltage(
            double requestedVolts, double angle_rad, double minAngle_rad, double maxAngle_rad) {
        if ((angle_rad <= minAngle_rad && requestedVolts < 0.0)
                || (angle_rad >= maxAngle_rad && requestedVolts > 0.0)) {
            return 0.0;
        }
        return requestedVolts;
    }
}
