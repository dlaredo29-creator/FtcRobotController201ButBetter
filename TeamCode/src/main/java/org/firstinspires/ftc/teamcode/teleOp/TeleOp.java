package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp")
public class TeleOp extends LinearOpMode {

    // ===================== Hardware =====================
    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private DcMotor turnTable, intake;
    private IMU imu;
    private Limelight3A limelight;

    // ===================== Shooter constants (kept for later use) =====================
    static final double tPR = 537.6;
    static final double tRPM = 450;
    double ticksPerSecond = (tRPM / 60.0) * tPR;

    // ===================== Intake toggle (kept for later use) =====================
    int intakevar = 0;
    boolean lastintakevar = false;

    // ===================== Turret tracking (TUNE THESE) =====================
    private static final double TRACK_KP = 0.05;         // power per degree of tx
    private static final double TRACK_MIN_POWER = 0.05;  // extra push to beat friction near target
    private static final double TRACK_MAX_POWER = 0.6;   // cap so it doesn't overshoot
    private static final double DEADBAND_DEG = 1.0;      // stop turning inside this error
    private static final int TARGET_TAG_ID = -1;         // set to your goal tag ID, -1 = any tag
    private static final long MAX_STALENESS_MS = 100;    // ignore old Limelight frames

    // ===================== Turret search (TUNE THESE) =====================
    private static final double SEARCH_POWER = 0.35;     // slower = Limelight detects more reliably
    private static final double LOST_GRACE_SEC = 0.3;    // hold still this long before searching

    // ===================== Turret soft limits (TUNE THESE) =====================
    // Encoder resets at init, so START THE TURRET CENTERED.
    private static final int TURRET_MIN_TICKS = -600;
    private static final int TURRET_MAX_TICKS = 600;

    // ===================== Turret state =====================
    private final ElapsedTime lostTimer = new ElapsedTime();
    private boolean searchingPositive = true;
    private boolean tracking = false;
    private double lastTx = 0;

    public double limelightDistance;
    public double predictedVelocity;

    @Override
    public void runOpMode() {
        initHardware();

        waitForStart();
        lostTimer.reset();

        while (opModeIsActive()) {
            updateTurret();
            updateDrive();
            telemetry.update();
        }

        turnTable.setPower(0);
        limelight.stop();
    }

    // ===================================================================
    private void initHardware() {
        limelight = hardwareMap.get(Limelight3A.class, "limelights");
        limelight.pipelineSwitch(1);

        frontLeftMotor = hardwareMap.get(DcMotor.class, "fLM");
        backLeftMotor = hardwareMap.get(DcMotor.class, "bLM");
        frontRightMotor = hardwareMap.get(DcMotor.class, "fRM");
        backRightMotor = hardwareMap.get(DcMotor.class, "bRM");
        turnTable = hardwareMap.get(DcMotor.class, "turn_Table");
        intake = hardwareMap.get(DcMotor.class, "intake");

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD); // double-check: other right motor is REVERSE
        backRightMotor.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
        imu.initialize(new IMU.Parameters(orientation));

        turnTable.setDirection(DcMotorSimple.Direction.REVERSE);
        turnTable.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turnTable.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turnTable.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // still reads encoder

        limelight.start();
    }

    // ===================================================================
    private LLResultTypes.FiducialResult findTarget() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return null;
        if (result.getStaleness() > MAX_STALENESS_MS) return null;

        List<LLResultTypes.FiducialResult> fids = result.getFiducialResults();
        if (fids == null) return null;

        for (LLResultTypes.FiducialResult f : fids) {
            if (TARGET_TAG_ID < 0 || f.getFiducialId() == TARGET_TAG_ID) {
                return f;
            }
        }
        return null;
    }

    // ===================================================================
    private void updateTurret() {
        LLResultTypes.FiducialResult target = findTarget();
        int pos = turnTable.getCurrentPosition();
        double power;

        if (target != null) {
            // ---------- TRACKING ----------
            double tx = target.getTargetXDegrees();
            lastTx = tx;
            tracking = true;
            lostTimer.reset();

            power = 0;
            if (Math.abs(tx) >= DEADBAND_DEG) {
                power = tx * TRACK_KP + Math.signum(tx) * TRACK_MIN_POWER;
            }
            power = Range.clip(power, -TRACK_MAX_POWER, TRACK_MAX_POWER);

            Position p = target.getTargetPoseRobotSpace().getPosition();
            limelightDistance = Math.hypot(p.x, p.z);
            predictedVelocity = -5470.45845 * Math.pow(limelightDistance, 3)
                    + 28119.1176 * Math.pow(limelightDistance, 2)
                    - 28133.7046 * limelightDistance
                    + 69253.209;

            telemetry.addData("Turret", "TRACKING tag %d", target.getFiducialId());
            telemetry.addData("tx (deg)", "%.2f", tx);
            telemetry.addData("Distance", "%.3f", limelightDistance);
            telemetry.addData("Predicted velocity", "%.1f", predictedVelocity);

        } else if (tracking && lostTimer.seconds() < LOST_GRACE_SEC) {
            // ---------- BRIEF DROPOUT: hold still ----------
            power = 0;
            telemetry.addData("Turret", "HOLDING (tag lost %.2fs)", lostTimer.seconds());

        } else {
            // ---------- SEARCHING ----------
            if (tracking) {
                // Just lost the tag: search toward the side it was last seen on
                searchingPositive = lastTx > 0;
                tracking = false;
            }

            // Reverse at the soft limits instead of on a timer
            if (pos >= TURRET_MAX_TICKS) searchingPositive = false;
            else if (pos <= TURRET_MIN_TICKS) searchingPositive = true;

            power = searchingPositive ? SEARCH_POWER : -SEARCH_POWER;
            telemetry.addData("Turret", "SEARCHING %s", searchingPositive ? "+" : "-");
        }

        // Safety: never drive past the soft limits, no matter the mode
        if ((pos >= TURRET_MAX_TICKS && power > 0) || (pos <= TURRET_MIN_TICKS && power < 0)) {
            power = 0;
        }

        turnTable.setPower(power);
        telemetry.addData("Turret pos (ticks)", pos);
        telemetry.addData("Turret power", "%.2f", power);
    }

    // ===================================================================
    private void updateDrive() {
        double forward = -gamepad1.left_stick_y;  // stick forward is negative
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        // Square the translation magnitude for finer control at low speed
        double magnitude = Math.hypot(forward, strafe);
        double angle = Math.atan2(forward, strafe);
        magnitude = magnitude * magnitude;
        forward = magnitude * Math.sin(angle);
        strafe = magnitude * Math.cos(angle);

        double frontLeftPower = forward + strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backLeftPower = forward - strafe + rotate;
        double backRightPower = forward + strafe - rotate;

        double max = Math.max(1.0, Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));

        frontLeftMotor.setPower(frontLeftPower / max);
        frontRightMotor.setPower(frontRightPower / max);
        backLeftMotor.setPower(backLeftPower / max);
        backRightMotor.setPower(backRightPower / max);
    }
}