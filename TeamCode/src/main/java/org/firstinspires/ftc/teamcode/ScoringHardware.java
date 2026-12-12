package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Config
public final class ScoringHardware {
    public static boolean skipUnchangedTeleOpWrites = false;
    public static int intakeReverseRampMs = 50;
    // Bench tuning values
    static final double rightOffset=0.17;
    static final double bothOffset=0.07;
    static final double INTAKE_POWER = 0.8;
    static final double TRANSFER_POWER = 1; // may work best if we just use intake value, this is an alternative for faster fire rate
    static final double REVERSE_POWER = -0.5; // works, may want to optimize
    static final double SHOOTER_POWER = 1100; // WORKS BUT NEEDS TUNING

    static final double FLOWER_LEFT_UP = .75+bothOffset;
    static final double FLOWER_RIGHT_UP = .25+rightOffset-bothOffset;
    static final double FLOWER_LEFT_BLOCK = 0.6+bothOffset;
    static final double FLOWER_RIGHT_BLOCK = 0.4+rightOffset-bothOffset;
    static final double FLOWER_LEFT_INTAKE = .2+bothOffset;
    static final double FLOWER_RIGHT_INTAKE = .8+rightOffset-bothOffset;
    static final double OUTTAKE_BLOCKER_BLOCKING = 0.5; // UNTESTED
    static final double OUTTAKE_BLOCKER_SHOOTING = 0.35; // UNTESTED

    private boolean shooterOn;
    private boolean teleOp;
    private double lastShooterVelocity = Double.NaN;
    private double lastIntakePower = Double.NaN;
    private final ElapsedTime intakeReverseTimer = new ElapsedTime();
    private double intakeReverseStartPower;
    private double lastFlowerLeft = Double.NaN;
    private double lastBlockerPosition = Double.NaN;
    private boolean shotTriggerWasHeld;
    private static final int SHOT_REVERSE_MS = 500;
    private double shotStarted = Double.NEGATIVE_INFINITY;
    private double shotReverseReachedAt = Double.POSITIVE_INFINITY;
    private final HardwareMap hardwareMap;
    private Servo flowerLeft;
    private Servo flowerRight;
    private Servo outtakeBlocker;

    private static final double TURRET_OFFSET_RADIANS = 0.38;
    private Servo turret;
    final DcMotor intake;
//    private final DcMotor transfer;
    private final DcMotorEx shooter;
    private final double shooterTarget;



    ScoringHardware(HardwareMap hardwareMap) {
        this(hardwareMap, SHOOTER_POWER);
    }

    ScoringHardware(HardwareMap hardwareMap, double shooterTarget) {
        this.shooterTarget = shooterTarget;
        this.hardwareMap = hardwareMap;
        intake = hardwareMap.get(DcMotor.class, "intake");
//        transfer = hardwareMap.get(DcMotor.class, "transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        turret = hardwareMap.get(Servo.class, "turret");

        stop();
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); we don't have a transfer motor
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(500,0,0,10);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidfCoefficients);

        shooter.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.REVERSE);
        centerTurret();
    }

    void updateTeleOp(Gamepad driver, Gamepad operator, double now) {
        updateTeleOp(driver, operator, now, shooterTarget);
    }

    void updateTeleOp(Gamepad driver, Gamepad operator, double now, double teleOpShooterTarget) {
        teleOp = skipUnchangedTeleOpWrites;
        boolean flywheelOff = driver.back || operator.back;
        boolean stopShot = driver.b || operator.b || flywheelOff;
        if (flywheelOff) {
            shooterOn = false;
        } else if (driver.y || operator.y) {
            shooterOn = true;
        }
        updateShot(!stopShot && (driver.left_trigger > 0.1 || operator.left_trigger > 0.1),
                driver.right_trigger_pressed || operator.right_trigger_pressed, !stopShot && (driver.x || operator.x),
                stopShot, now, teleOpShooterTarget);
        if (driver.dpad_down || operator.dpad_down) {
            flowerIntake();
        } else if (driver.dpad_right || operator.dpad_right) {
            flowerBlock();
        } else if (driver.dpad_up || operator.dpad_up) {
            flowerUp();
        }
    }

    private void updateShot(boolean intakeHeld, boolean shotTriggerHeld, boolean clearHeld,
                            boolean stopShot, double now, double teleOpShooterTarget) {
        if (!shotTriggerHeld || clearHeld || stopShot || !shooterOn) {
            shotStarted = Double.NEGATIVE_INFINITY;
        } else if (!shotTriggerWasHeld) {
            shotStarted = now;
            shotReverseReachedAt = Double.POSITIVE_INFINITY;
        }
        shotTriggerWasHeld = shotTriggerHeld;

        double elapsed = now - shotStarted;
        double fullReverseTime = now - shotReverseReachedAt;
        double reverseHoldSeconds = SHOT_REVERSE_MS / 1000.0;
        boolean shooting = Double.isFinite(shotStarted) && fullReverseTime < reverseHoldSeconds + 1.0;
        boolean reversing = shooting && elapsed >= 1.0 && fullReverseTime < reverseHoldSeconds;
        if (shooting) {
            blockerShoot();
        } else {
            blockerBlock();
        }
        update(intakeHeld && !shooting, shooterOn ? teleOpShooterTarget : 0,
                shooting && !reversing, clearHeld || reversing);
        if (reversing && lastIntakePower == REVERSE_POWER) {
            shotReverseReachedAt = Math.min(shotReverseReachedAt, now);
        }
    }

    void update(boolean intakeHeld, boolean spinHeld, boolean transferHeld, boolean clearHeld) {
        update(intakeHeld, spinHeld ? shooterTarget : 0, transferHeld, clearHeld);
    }

    private void update(boolean intakeHeld, double shooterVelocity, boolean transferHeld, boolean clearHeld) {
        if (clearHeld) {
            setPowers(REVERSE_POWER, REVERSE_POWER, shooterVelocity);
            return;
        }

        setPowers(intakeHeld ? INTAKE_POWER : 0,
                transferHeld ? TRANSFER_POWER : 0,
                shooterVelocity);
    }
    public Command intakeOnNothingElseCommand = instant(() -> update(true,false,false,false));
    public Command allOffCommand = instant(() -> update(false,false,false,false));
    public Command intakeAndFlywheelCommand = instant(() -> update(true,true,false,false));
    public Command transferAndFlywheelCommand = instant(() -> update(false,true,true,false));
    public Command spinUpOnlyCommand = instant(() -> update(false,true,false,false));
//    public Command waitForFlywheel = waitUntil(() -> shooter.getVelocity()>(SHOOTER_POWER-41));

    double getCommandedShooterVelocity() {
        return lastShooterVelocity;
    }

    double getMeasuredShooterVelocity() {
        return shooter.getVelocity();
    }

    void setPowers(double intakePower, double transferPower, double shooterPower) {
        if (!teleOp || lastShooterVelocity != shooterPower) {
            shooter.setVelocity(shooterPower);
            lastShooterVelocity = shooterPower;
        }
        setIntakePower(transferPower != 0 ? transferPower : intakePower);
    }

    private void setIntakePower(double requestedIntake) {
        int rampMs = intakeReverseRampMs;
        if (requestedIntake >= 0 || rampMs <= 0) {
            intakeReverseStartPower = 0;
        } else if (intakeReverseStartPower == 0 && lastIntakePower > 0) {
            intakeReverseStartPower = lastIntakePower;
            intakeReverseTimer.reset();
        }
        if (intakeReverseStartPower > 0) {
            double progress = Math.min(1.0, intakeReverseTimer.milliseconds() / rampMs);
            if (progress < 1.0) {
                requestedIntake = intakeReverseStartPower + (requestedIntake - intakeReverseStartPower) * progress;
            } else {
                intakeReverseStartPower = 0;
            }
        }
        if (!teleOp || lastIntakePower != requestedIntake) {
            intake.setPower(requestedIntake);
            lastIntakePower = requestedIntake;
        }
    }

    private void initFlower() {
        if (flowerLeft == null || flowerRight == null) {
            flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
            flowerRight = hardwareMap.get(Servo.class, "flowerRight");
        }
    }

    private void initOuttakeBlocker() {
        if (outtakeBlocker == null) {
            outtakeBlocker = hardwareMap.get(Servo.class, "outtakeBlocker");
        }
    }

    private void setFlower(double left, double right) {
        initFlower();
        if (!teleOp || lastFlowerLeft != left) {
            flowerLeft.setPosition(left);
            flowerRight.setPosition(right);
            lastFlowerLeft = left;
        }
    }

    void flowerUp() {
        setFlower(FLOWER_LEFT_UP, FLOWER_RIGHT_UP);
    }
    public Command flowerUpCommand = instant(() -> flowerUp());

    void flowerBlock() {
        setFlower(FLOWER_LEFT_BLOCK, FLOWER_RIGHT_BLOCK);
    }
    public Command flowerBlockCommand = instant(() -> flowerBlock());

    void flowerIntake() {
        setFlower(FLOWER_LEFT_INTAKE, FLOWER_RIGHT_INTAKE);
    }
    public Command flowerIntakeCommand = instant(() -> flowerIntake());

    private void setBlocker(double position) {
        initOuttakeBlocker();
        if (!teleOp || lastBlockerPosition != position) {
            outtakeBlocker.setPosition(position);
            lastBlockerPosition = position;
        }
    }

    void blockerBlock() {
        setBlocker(OUTTAKE_BLOCKER_BLOCKING);
    }
    public Command blockerBlockCommand = instant(() -> blockerBlock());

    void blockerShoot() {
        setBlocker(OUTTAKE_BLOCKER_SHOOTING);
    }
    public Command blockerShootCommand = instant(() -> blockerShoot());

    public Command shootSequence(){
        return sequential(
                spinUpOnlyCommand,
                waitMs(2000),
                alreadyOnFlywheelShootSequenceKeepOn()
        );
    }
    public Command alreadyOnFlywheelShootSequenceKeepOn(){
        return sequential(
                blockerShootCommand,
                transferAndFlywheelCommand,
                waitMs(1000),
                waitUntil(() -> {
                    setIntakePower(REVERSE_POWER);
                    return lastIntakePower == REVERSE_POWER;
                }),
                waitMs(SHOT_REVERSE_MS),
                transferAndFlywheelCommand,
                waitMs(1000),
                blockerBlockCommand,
                spinUpOnlyCommand
        );
    }

    Command waitForFlywheel(double tolerance, double timeout) {
        ElapsedTime wait = new ElapsedTime();
        double[] readySince = {Double.POSITIVE_INFINITY};
        return sequential(
                instant(wait::reset),
                waitUntil(() -> {
                    double elapsed = wait.seconds();
                    if (Math.abs(shooter.getVelocity() - shooterTarget) <= tolerance) {
                        readySince[0] = Math.min(readySince[0], elapsed);
                    } else {
                        readySince[0] = Double.POSITIVE_INFINITY;
                    }
                    return elapsed - readySince[0] >= 0.15 || elapsed >= timeout;
                }));
    }

    void autoAimTurret(double x, double y, double heading, double hiveAngle){
        double wantedServoAngle=0;
//        wantedServoAngle = heading-hiveAngle;
//        wantedServoAngle=wantedServoAngle;

        wantedServoAngle= AngleUnit.normalizeDegrees(Math.toDegrees(heading - hiveAngle - TURRET_OFFSET_RADIANS));

        double servoPosition = ((129.72973/2)-wantedServoAngle)/129.72973;
        if (servoPosition>1)
            servoPosition=1;
        else if (servoPosition<0) {
            servoPosition=0;
        }

        turret.setPosition(servoPosition);


    }
    void centerTurret(){

        autoAimTurret(0,0,0,0);
    }

    void stop() {
        lastShooterVelocity = Double.NaN;
        lastIntakePower = Double.NaN;
        lastBlockerPosition = Double.NaN;
        setPowers(0, 0, 0);
        if (outtakeBlocker != null) {
            blockerBlock();
        }
    }
}
