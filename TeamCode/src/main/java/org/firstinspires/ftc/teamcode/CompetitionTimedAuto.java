package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Wheels only: drive forward for 2 seconds, then stop. */
@Autonomous(name = "Competition Timed Wheels", group = "Competition")
public class CompetitionTimedAuto extends LinearOpMode {
    // 0.40 = 40% motor power. Timed movement does not guarantee a distance.
    private static final double DRIVE_POWER = 0.40;
    // Order: front left, front right, back left, back right.
    private final DcMotor[] drive = new DcMotor[4];

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            drive[0] = findMotor("leftFrontDrive", "left_front_drive");
            drive[1] = findMotor("rightFrontDrive", "right_front_drive");
            drive[2] = findMotor("leftBackDrive", "left_back_drive");
            drive[3] = findMotor("rightBackDrive", "right_back_drive");

            for (DcMotor motor : drive) {
                motor.setPower(0);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }

            // Same directions as RoboSapiens Main TeleOp.
            drive[0].setDirection(DcMotor.Direction.REVERSE);
            drive[2].setDirection(DcMotor.Direction.REVERSE);
            drive[1].setDirection(DcMotor.Direction.FORWARD);
            drive[3].setDirection(DcMotor.Direction.FORWARD);

            telemetry.addLine("READY: forward for 2 seconds, then stop.");
            telemetry.addData("Motor power", DRIVE_POWER);
            telemetry.addLine("Wheels only. Press START when ready.");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) return;

            if (!moveFor("1: Forward", DRIVE_POWER, 0, 2.0)) return;

            telemetry.addLine("Finished. All drive motors stopped.");
            telemetry.update();
        } finally {
            stopDrive();
        }
    }

    /** Positive forward moves ahead; negative strafe moves left, matching TeleOp. */
    private boolean moveFor(String label, double forward, double strafe, double seconds)
            throws InterruptedException {
        if (!opModeIsActive()) return false;

        telemetry.addData("Step", label);
        telemetry.addData("Duration", "%.1f seconds", seconds);
        telemetry.update();
        if (!opModeIsActive()) return false;

        try {
            drive[0].setPower(forward + strafe);
            drive[1].setPower(forward - strafe);
            drive[2].setPower(forward - strafe);
            drive[3].setPower(forward + strafe);

            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.seconds() < seconds) {
                sleep(10);
            }
            return opModeIsActive();
        } finally {
            stopDrive();
        }
    }

    private DcMotor findMotor(String primary, String alternate) {
        DcMotor motor = hardwareMap.tryGet(DcMotor.class, primary);
        if (motor == null) motor = hardwareMap.tryGet(DcMotor.class, alternate);
        if (motor == null) {
            throw new IllegalArgumentException("Missing drive motor: " + primary + " or " + alternate);
        }
        return motor;
    }

    private void stopDrive() {
        for (DcMotor motor : drive) {
            if (motor != null) motor.setPower(0);
        }
    }
}

