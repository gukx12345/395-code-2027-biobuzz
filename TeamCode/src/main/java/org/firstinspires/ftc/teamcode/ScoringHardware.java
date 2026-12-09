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

@Config
public final class ScoringHardware {
    public static boolean skipUnchangedTeleOpWrites = false;
    // Bench tuning values
    static final double rightOffset=0.04;
    static final double bothOffset=0.075;
    static final double INTAKE_POWER = 0.8;
    static final double TRANSFER_POWER = 1; // may work best if we just use intake value, this is an alternative for faster fire rate
    static final double REVERSE_POWER = -0.5; // works, may want to optimize
    static final double SHOOTER_POWER = 1080; // WORKS BUT NEEDS TUNING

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
    private double lastFlowerLeft = Double.NaN;
    private double lastBlockerPosition = Double.NaN;
    private boolean shotTriggerWasHeld;
    private static final int SHOT_REVERSE_MS = 200;
    private double shotStarted = Double.NEGATIVE_INFINITY;
    private final HardwareMap hardwareMap;
    private Servo flowerLeft;
    private Servo flowerRight;
    private Servo outtakeBlocker;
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

        stop();
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); we don't have a transfer motor
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(500,0,0,10);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidfCoefficients);

        shooter.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.REVERSE);
    }

    void updateTeleOp(Gamepad driver, Gamepad operator, double now) {
        teleOp = skipUnchangedTeleOpWrites;
        boolean stopShot = driver.b || operator.b;
        if (driver.y || operator.y) {
            shooterOn = true;
        }
        if (stopShot) {
            shooterOn = false;
        }
        updateTeleOp(driver.left_trigger > 0.1 || operator.left_trigger > 0.1,
                shooterOn, driver.right_trigger_pressed || operator.right_trigger_pressed,
                driver.x || operator.x, stopShot, now);
        if (driver.dpad_down || operator.dpad_down) {
            flowerIntake();
        } else if (driver.dpad_right || operator.dpad_right) {
            flowerBlock();
        } else if (driver.dpad_up || operator.dpad_up) {
            flowerUp();
        }
    }

    private void updateTeleOp(boolean intakeHeld, boolean shooterOn, boolean shotTriggerHeld,
                      boolean clearHeld, boolean stopShot, double now) {
        if (!shotTriggerHeld || clearHeld || stopShot) {
            shotStarted = Double.NEGATIVE_INFINITY;
        } else if (!shotTriggerWasHeld) {
            shotStarted = now;
        }
        shotTriggerWasHeld = shotTriggerHeld;

        double elapsed = now - shotStarted;
        double reverseEnds = 1.0 + SHOT_REVERSE_MS / 1000.0;
        boolean shooting = elapsed < reverseEnds + 1.0;
        boolean reversing = elapsed >= 1.0 && elapsed < reverseEnds;
        if (shooting) {
            blockerShoot();
        } else {
            blockerBlock();
        }
        update(intakeHeld && !shooting, shooterOn, shooting && !reversing, clearHeld || reversing);
    }

    void update(boolean intakeHeld, boolean spinHeld, boolean transferHeld, boolean clearHeld) {
        if (clearHeld) {
            setPowers(REVERSE_POWER, REVERSE_POWER, spinHeld ? shooterTarget : 0);
            return;
        }

        setPowers(intakeHeld ? INTAKE_POWER : 0,
                transferHeld ? TRANSFER_POWER : 0,
                spinHeld ? shooterTarget : 0);
    }
    public Command intakeOnNothingElseCommand = instant(() -> update(true,false,false,false));
    public Command allOffCommand = instant(() -> update(false,false,false,false));
    public Command intakeAndFlywheelCommand = instant(() -> update(true,true,false,false));
    public Command transferAndFlywheelCommand = instant(() -> update(false,true,true,false));
    public Command spinUpOnlyCommand = instant(() -> update(false,true,false,false));
    public Command spinUpPlusReverse = instant(() -> update(false,true,false,true));
//    public Command waitForFlywheel = waitUntil(() -> shooter.getVelocity()>(SHOOTER_POWER-41));

    void setPowers(double intakePower, double transferPower, double shooterPower) {
        if (!teleOp || lastShooterVelocity != shooterPower) {
            shooter.setVelocity(shooterPower);
            lastShooterVelocity = shooterPower;
        }
        double requestedIntake = transferPower != 0 ? transferPower : intakePower;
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
                spinUpPlusReverse,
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
