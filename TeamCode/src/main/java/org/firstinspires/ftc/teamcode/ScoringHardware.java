package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

final class ScoringHardware {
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

    private boolean shotTriggerWasHeld;
    private double shotStarted = Double.NEGATIVE_INFINITY;
    private final HardwareMap hardwareMap;
    private Servo flowerLeft;
    private Servo flowerRight;
    private Servo outtakeBlocker;
    final DcMotor intake;
//    private final DcMotor transfer;
    private final DcMotorEx shooter;

    ScoringHardware(HardwareMap hardwareMap) {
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

    void updateTeleOp(boolean intakeHeld, boolean shooterOn, boolean shotTriggerHeld,
                      boolean clearHeld, double now) {
        if (!shotTriggerHeld || clearHeld) {
            shotStarted = Double.NEGATIVE_INFINITY;
        } else if (!shotTriggerWasHeld) {
            shotStarted = now;
        }
        shotTriggerWasHeld = shotTriggerHeld;

        double elapsed = now - shotStarted;
        boolean shooting = elapsed < 2.25;
        boolean reversing = shooting && elapsed >= 1.0 && elapsed < 1.25;
        if (shooting) {
            blockerShoot();
        } else {
            blockerBlock();
        }
        update(intakeHeld && !shooting, shooterOn, shooting && !reversing, clearHeld || reversing);
    }

    void update(boolean intakeHeld, boolean spinHeld, boolean transferHeld, boolean clearHeld) {
        if (clearHeld) {
            setPowers(REVERSE_POWER, REVERSE_POWER, spinHeld ? SHOOTER_POWER : 0);
            return;
        }

        setPowers(intakeHeld ? INTAKE_POWER : 0,
                transferHeld ? TRANSFER_POWER : 0,
                spinHeld ? SHOOTER_POWER : 0);
    }
    public Command intakeOnNothingElseCommand = instant(() -> update(true,false,false,false));
    public Command allOffCommand = instant(() -> update(false,false,false,false));
    public Command intakeAndFlywheelCommand = instant(() -> update(true,true,false,false));
    public Command transferAndFlywheelCommand = instant(() -> update(false,true,true,false));
    public Command spinUpOnlyCommand = instant(() -> update(false,true,false,false));
    public Command spinUpPlusReverse = instant(() -> update(false,true,false,true));
//    public Command waitForFlywheel = waitUntil(() -> shooter.getVelocity()>(SHOOTER_POWER-41));

    void setPowers(double intakePower, double transferPower, double shooterPower) {
        shooter.setVelocity(shooterPower);
        intake.setPower(intakePower);
        if (transferPower != 0){
            intake.setPower(transferPower);
        }
//        intake.setPower(transferPower); //set to intake for now, used to be transfer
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

    void flowerUp() {
        initFlower();
        flowerLeft.setPosition(FLOWER_LEFT_UP);
        flowerRight.setPosition(FLOWER_RIGHT_UP);
    }
    public Command flowerUpCommand = instant(() -> flowerUp());

    void flowerBlock() {
        initFlower();
        flowerLeft.setPosition(FLOWER_LEFT_BLOCK);
        flowerRight.setPosition(FLOWER_RIGHT_BLOCK);
    }
    public Command flowerBlockCommand = instant(() -> flowerBlock());

    void flowerIntake() {
        initFlower();
        flowerLeft.setPosition(FLOWER_LEFT_INTAKE);
        flowerRight.setPosition(FLOWER_RIGHT_INTAKE);
    }
    public Command flowerIntakeCommand = instant(() -> flowerIntake());

    void blockerBlock() {
        initOuttakeBlocker();
        outtakeBlocker.setPosition(OUTTAKE_BLOCKER_BLOCKING);
    }
    public Command blockerBlockCommand = instant(() -> blockerBlock());

    void blockerShoot() {
        initOuttakeBlocker();
        outtakeBlocker.setPosition(OUTTAKE_BLOCKER_SHOOTING);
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
                waitMs(250),
                transferAndFlywheelCommand,
                waitMs(1000),
                blockerBlockCommand,
                spinUpOnlyCommand
        );
    }

    void stop() {
        setPowers(0, 0, 0);
    }
}
