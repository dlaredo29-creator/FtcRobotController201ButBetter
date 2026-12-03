package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp (name = "ATT")
public class ATT extends OpMode {

    private Limelight3A limelights;
    private IMU imu;

    private static final double tTP = 0.05;
    private static final double mP = 1; // max power
    private static final double sT = 1; // stop turning
    private final ElapsedTime searchTimer = new ElapsedTime();

    private boolean sL = true;
    private static final double sP = 0.2;   // slow scan speed
    private static final double wT = 1.2; // seconds before switching direction
    private DcMotor turnTable;

    @Override
    public void init() {
        limelights = hardwareMap.get(Limelight3A.class, "limelights");
        imu = hardwareMap.get(IMU.class, "imu");
        turnTable = hardwareMap.get(DcMotor.class, "turn_Table");
        turnTable.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turnTable.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turnTable.setDirection(DcMotorSimple.Direction.REVERSE);
        limelights.pipelineSwitch(8);
        limelights.start();
    }

    @Override
    public void loop() {

        LLResult llResult = limelights.getLatestResult();
        if (llResult != null && llResult.isValid()) {

            double tx = llResult.getTx();
            double turnPower = tx * tTP;

            if (Math.abs(tx) < sT) {
                turnPower = 0;

            }

            turnPower = Math.max(-mP, Math.min(mP, turnPower));
            turnTable.setPower(turnPower);
            telemetry.addData("tag detected", true);
            telemetry.addData("tx (deg)", tx);
            telemetry.addData("turn power", turnPower);

        } else {

            if (searchTimer.seconds() > wT) {
                sL = !sL;
                searchTimer.reset();

            }

            double searchPower = sL ? sP : -sP;
            turnTable.setPower(searchPower);
            telemetry.addData("Tag Detected", false);
            telemetry.addData("Searching", sL ? "Left" : "Right");

        }
    }
}
