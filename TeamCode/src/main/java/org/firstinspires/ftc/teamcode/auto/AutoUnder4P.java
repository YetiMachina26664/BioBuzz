package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class AutoUnder4P extends LinearOpMode {
    private Follower follower;
    private Servo gateNectar;
    private DcMotorEx flywheel;
    private DcMotor intake = null;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(56, 110, 90);
    private final Pose point2 = poseFactory.of(16, 110, 0);


    public double toTPS6000(double rpm) {
        return (rpm * 28) / 60;
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // 1. Rev flywheel to proper RPM (500 RPM)
                instant(() -> flywheel.setVelocity(toTPS6000(3400))),
                // 2. Wait 3/4 second for flywheel to spin up
                waitMs(750.0),
                // 3. Open gate
                instant(() -> gateNectar.setPosition(0.7)),
                // 4. Wait 3 seconds with gate open
                waitMs(4000.0),
                // 5. Close gate and stop flywheel
                instant(() -> {
                    gateNectar.setPosition(0.0);
                    flywheel.setVelocity(0);
                }),
                // 6. Follow the curved paths
                follow(follower, path1()),
                // 7. Park
                follow(follower, path2())

        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        gateNectar = hardwareMap.get(Servo.class, "gateNectar");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setDirection(DcMotor.Direction.REVERSE);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setPower(0.0);

        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).reverseTangent();
    }
}
