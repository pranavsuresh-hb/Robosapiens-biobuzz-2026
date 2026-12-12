/*
 * MIT License
 * Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "RoboSapiens Main TeleOp", group = "Main")
public class BioBuzzStarterbotTeleopMecanum2 extends OpMode {

    private DcMotor leftFrontDrive;
    private DcMotor rightFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightBackDrive;

    private DcMotorEx launcher;
    private DcMotor intake;

    private CRServo leftIntakeServo;
    private CRServo rightIntakeServo;
    private CRServo windmillServo;

    // Mounting seen in the supplied photos. Recheck if the Control Hub is moved.
    // FORWARD is toward the intake; RIGHT is the robot's right, viewed from behind.
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO_FACING =
            RevHubOrientationOnRobot.LogoFacingDirection.FORWARD;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB_FACING =
            RevHubOrientationOnRobot.UsbFacingDirection.RIGHT;
    private IMU imu;
    private double headingRadians;
    private boolean headingResetWasPressed;

    // Launcher target and feeding threshold are 10% above their original values.
    public final int LAUNCHER_TARGET_VELOCITY = 1375;
    public final int LAUNCHER_MIN_VELOCITY = 1320;
    private static final double INTAKE_POWER = 1.0;

    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;

    private double intakePower;

    @Override
    public void init() {
        leftFrontDrive =
                hardwareMap.get(DcMotor.class, "leftFrontDrive");
        rightFrontDrive =
                hardwareMap.get(DcMotor.class, "rightFrontDrive");
        leftBackDrive =
                hardwareMap.get(DcMotor.class, "leftBackDrive");
        rightBackDrive =
                hardwareMap.get(DcMotor.class, "rightBackDrive");

        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");

        leftIntakeServo =
                hardwareMap.get(CRServo.class, "leftIntake");
        rightIntakeServo =
                hardwareMap.get(CRServo.class, "rightIntake");
        windmillServo =
                hardwareMap.get(CRServo.class, "windmillServo");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5)
        );

        rightIntakeServo.setDirection(
                DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(
                DcMotorSimple.Direction.REVERSE);

        stopAllOutputs();
        // Explicitly leave autonomous position-control modes before manual driving.
        leftFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        imu = hardwareMap.get(IMU.class, "imu");
        if (!imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                HUB_LOGO_FACING, HUB_USB_FACING)))) {
            throw new IllegalStateException("IMU initialization failed; check the device named imu.");
        }
        // INIT defines field-forward. Y can re-zero while facing the desired direction.
        // Do not reset again at START: keep the direction verified in the INIT preview.
        imu.resetYaw();
        headingResetWasPressed = gamepad1.y;
        init_loop();
    }

    @Override
    public void init_loop() {
        // Keep every motor and servo stopped before START.
        stopAllOutputs();

        // Calculate wheel powers for inspection ONLY.
        // This method does not send power to the motors.
        calculateFieldCentricPowers(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        // Preview mechanism commands without sending them to the hardware.
        boolean feedReady = gamepad1.right_bumper
                && launcher.getVelocity() > LAUNCHER_MIN_VELOCITY;
        intakePower = (gamepad1.right_trigger - gamepad1.left_trigger) * INTAKE_POWER;
        if (gamepad1.right_bumper) intakePower = 0;
        intakePower = Math.max(-INTAKE_POWER, Math.min(INTAKE_POWER, intakePower));
        showOutputCommands(feedReady ? 1.0 : 0.0);
    }

    @Override
    public void start() {
        stopAllOutputs();
    }

    @Override
    public void loop() {
        // Left stick translates relative to the field; right stick commands turning.
        mecanumDrive(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        // Proportional trigger control up to 100% intake power.
        intakePower =
                (gamepad1.right_trigger - gamepad1.left_trigger) * INTAKE_POWER;

        // Original launcher + automatic windmill feeding.
        launch();

        // Keep intake commands within 100% power.
        intakePower = Math.max(-INTAKE_POWER, Math.min(INTAKE_POWER, intakePower));

        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        showOutputCommands(windmillServo.getPower());
    }

    /** Calculate field-relative wheel commands without sending power to hardware. */
    private void calculateFieldCentricPowers(double forward, double strafe, double rotate) {
        // One reset per press; holding Y must not repeatedly redefine field-forward.
        if (gamepad1.y && !headingResetWasPressed) imu.resetYaw();
        headingResetWasPressed = gamepad1.y;
        headingRadians = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if (!Double.isFinite(headingRadians)) {
            stopAllOutputs();
            throw new IllegalStateException("Invalid IMU heading; robot stopped.");
        }

        double cos = Math.cos(headingRadians);
        double sin = Math.sin(headingRadians);
        double robotForward = forward * cos - strafe * sin;
        double robotStrafe = strafe * cos + forward * sin;
        calculateWheelPowers(robotForward, robotStrafe, rotate);
    }

    /**
     * Calculates normalized wheel commands only.
     * It does NOT move the robot.
     */
    private void calculateWheelPowers(
            double forward,
            double strafe,
            double rotate
    ) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(
                Math.abs(leftFrontPower),
                Math.abs(rightFrontPower)
        );
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }
    }

    private void mecanumDrive(
            double forward,
            double strafe,
            double rotate
    ) {
        calculateFieldCentricPowers(forward, strafe, rotate);

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    private void launch() {
        boolean shooting = gamepad1.right_bumper;
        launcher.setVelocity(shooting ? LAUNCHER_TARGET_VELOCITY : 0);

        // Shooting takes priority over both intake triggers. The motor and
        // front rollers receive this zero command later in loop().
        if (shooting) {
            intakePower = 0;
        }

        if (shooting
                && launcher.getVelocity() > LAUNCHER_MIN_VELOCITY) {
            windmillServo.setPower(1.0);
        } else {
            windmillServo.setPower(0);
        }
    }

    private void showOutputCommands(double windmillPower) {
        telemetry.clearAll();
        telemetry.addData("Drive", "FIELD-CENTRIC v2");
        telemetry.addData("Heading (Y: reset)", "%.1f deg", Math.toDegrees(headingRadians));
        telemetry.addData("Sticks forward / right / turn", "%.2f / %.2f / %.2f",
                -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        telemetry.addData(
                "Front left / front right",
                "%.0f%% / %.0f%%",
                leftFrontPower * 100,
                rightFrontPower * 100
        );
        telemetry.addData(
                "Back left / back right",
                "%.0f%% / %.0f%%",
                leftBackPower * 100,
                rightBackPower * 100
        );
        telemetry.addData("Intake motor", "%.0f%%", intakePower * 100);
        telemetry.addData("Left intake servo", "%.0f%%", intakePower * 100);
        telemetry.addData("Right intake servo", "%.0f%%", intakePower * 100);
        // The launcher uses a velocity target, not a fixed power percentage.
        telemetry.addData("Launcher target", "%d ticks/sec",
                gamepad1.right_bumper ? LAUNCHER_TARGET_VELOCITY : 0);
        telemetry.addData("Windmill power", "%.0f%%", windmillPower * 100);
        telemetry.update();
    }

    private void stopAllOutputs() {
        if (leftFrontDrive != null) leftFrontDrive.setPower(0);
        if (rightFrontDrive != null) rightFrontDrive.setPower(0);
        if (leftBackDrive != null) leftBackDrive.setPower(0);
        if (rightBackDrive != null) rightBackDrive.setPower(0);

        if (intake != null) intake.setPower(0);

        if (launcher != null) {
            launcher.setVelocity(0);
            launcher.setPower(0);
        }

        if (leftIntakeServo != null) leftIntakeServo.setPower(0);
        if (rightIntakeServo != null) rightIntakeServo.setPower(0);
        if (windmillServo != null) windmillServo.setPower(0);
    }

    @Override
    public void stop() {
        stopAllOutputs();
    }
}
