package frc.robot.subsystems.arm;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.devices.motor.MotorConfig.GravityType;
import frc.robot.generated.TunerConstants;

/**
 * Constants for the two-joint arm (shoulder + wrist).
 *
 * Values identified as placeholders are starting points only. In particular, the
 * 2019 Team 254 binder documents the final 12:36 chain stage, but not the complete
 * shoulder/wrist gearbox reductions, encoder zero offsets, or joint travel limits.
 */
public final class ArmConstants {

    private ArmConstants() {}

    // -------------------------------------------------------------------------
    // CAN configuration
    // -------------------------------------------------------------------------

    // Fabricated IDs. Confirm that these do not conflict with other CAN devices.
    public static final int SHOULDER_MOTOR_ID = 18;
    public static final int WRIST_MOTOR_ID = 19;
    public static final String CANBUS = TunerConstants.kCANBus.getName();

    // These depend on motor mounting and wiring; verify on the assembled robot.
    public static final boolean SHOULDER_INVERTED = false;
    public static final boolean WRIST_INVERTED = true;
    public static final boolean BRAKE = true;
    public static final double SUPPLY_CURRENT_LIMIT_A = 35.0;
    public static final double IDLE_VOLTS = 0.01;

    public static final double ANGLE_TOLERANCE_deg = 1;

    // -------------------------------------------------------------------------
    // Mechanical dimensions and gearing
    // -------------------------------------------------------------------------

    // Team 254's final arm was 21 in center-to-center from shoulder to wrist.
    public static final double SHOULDER_TO_WRIST_LENGTH_M = 21.0 * 0.0254;

    // The binder specifies a 12:36 sprocket stage (3:1), but not the preceding
    // gearbox ratio. A 30:1 pre-chain ratio is fabricated as a starting estimate.
    // Replace these total ratios with the actual measured/mechanical ratios.
    public static final double FINAL_CHAIN_RATIO = 36.0 / 12.0;
    public static final double SHOULDER_PRE_CHAIN_RATIO = 30.0; // PLACEHOLDER
    public static final double WRIST_PRE_CHAIN_RATIO = 30.0;    // PLACEHOLDER
    public static final double SHOULDER_GEAR_RATIO = SHOULDER_PRE_CHAIN_RATIO * FINAL_CHAIN_RATIO;
    public static final double WRIST_GEAR_RATIO = WRIST_PRE_CHAIN_RATIO * FINAL_CHAIN_RATIO;

    // Motor reports mechanism position in joint rotations after the configured ratio.
    // Public Arm APIs use radians.
    public static final double TWO_PI = 2.0 * Math.PI;

    // -------------------------------------------------------------------------
    // Joint limits (PLACEHOLDERS -- measure against the actual hard stops/collision envelope)
    // -------------------------------------------------------------------------

    public static final double SHOULDER_MIN_ANGLE_RAD = Math.toRadians(-120.0);
    public static final double SHOULDER_MAX_ANGLE_RAD = Math.toRadians(120.0);
    public static final double WRIST_MIN_ANGLE_RAD = Math.toRadians(-150.0);
    public static final double WRIST_MAX_ANGLE_RAD = Math.toRadians(150.0);

    public static final double SHOULDER_TOLERANCE_RAD = Math.toRadians(2.0);
    public static final double WRIST_TOLERANCE_RAD = Math.toRadians(2.0);

    // -------------------------------------------------------------------------
    // Shoulder gains / motion profile (PLACEHOLDERS; tune on the robot)
    // Motion Magic values use mechanism rotations, rotations/sec, etc.
    // -------------------------------------------------------------------------

    public static final double SHOULDER_kS = 0.10;
    public static final double SHOULDER_kV = 0.35;
    public static final double SHOULDER_kA = 0.02;
    public static final double SHOULDER_kG = 0.20;
    public static final double SHOULDER_kP = 16.0;
    public static final double SHOULDER_kI = 0.0;
    public static final double SHOULDER_kD = 0.8;
    public static final GravityType SHOULDER_GRAVITY = GravityType.ARM;
    public static final double SHOULDER_MM_CRUISE_VELOCITY_RPS = 0.45;
    public static final double SHOULDER_MM_ACCELERATION_RPS2 = 0.90;
    public static final double SHOULDER_MM_JERK_RPS3 = 8.0;

    // -------------------------------------------------------------------------
    // Wrist gains / motion profile (PLACEHOLDERS; tune on the robot)
    // -------------------------------------------------------------------------

    public static final double WRIST_kS = 0.08;
    public static final double WRIST_kV = 0.30;
    public static final double WRIST_kA = 0.015;
    public static final double WRIST_kG = 0.10;
    public static final double WRIST_kP = 14.0;
    public static final double WRIST_kI = 0.0;
    public static final double WRIST_kD = 0.6;
    public static final GravityType WRIST_GRAVITY = GravityType.ARM;
    public static final double WRIST_MM_CRUISE_VELOCITY_RPS = 0.60;
    public static final double WRIST_MM_ACCELERATION_RPS2 = 1.20;
    public static final double WRIST_MM_JERK_RPS3 = 10.0;

    // -------------------------------------------------------------------------
    // Simulation and manual-control configuration (PLACEHOLDERS)
    // -------------------------------------------------------------------------

    public static final DCMotor SHOULDER_SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final DCMotor WRIST_SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
    public static final double SHOULDER_SIM_MOI = 0.035;
    public static final double WRIST_SIM_MOI = 0.010;
    public static final double MAX_MANUAL_VOLTS = 6.0;

    // Visualization only: the binder specifies shoulder-to-wrist length, but not
    // the length of the intake/end-effector beyond the wrist pivot.
    public static final double WRIST_VISUAL_LENGTH_M = 0.15;

    // Controls
    public static final double TRIGGER_THRESHOLD = 0.5;
    
}
