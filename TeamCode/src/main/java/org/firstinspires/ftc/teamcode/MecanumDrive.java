package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.*;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.HolonomicController;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.TimeTurn;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.DownsampledWriter;
import com.acmerobotics.roadrunner.ftc.Encoder;
import com.acmerobotics.roadrunner.ftc.FlightRecorder;
import com.acmerobotics.roadrunner.ftc.LazyHardwareMapImu;
import com.acmerobotics.roadrunner.ftc.LazyImu;
import com.acmerobotics.roadrunner.ftc.LynxFirmware;
import com.acmerobotics.roadrunner.ftc.OverflowEncoder;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;
import com.acmerobotics.roadrunner.ftc.RawEncoder;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.messages.DriveCommandMessage;
import org.firstinspires.ftc.teamcode.messages.MecanumCommandMessage;
import org.firstinspires.ftc.teamcode.messages.MecanumLocalizerInputsMessage;
import org.firstinspires.ftc.teamcode.messages.PoseMessage;
import org.firstinspires.ftc.teamcode.tuning.auto.core.AutoTuneStorage;
import org.firstinspires.ftc.teamcode.turret.Drawing;

import java.lang.Math;
import java.util.Arrays;
import java.util.LinkedList;
import java.util.List;

@Config
public final class MecanumDrive {
    /** Tên motor trong Robot Configuration. Mỗi OpMode chỉ lấy các motor cần dùng. */
    public static final class MotorConfig {
        public String name;

        private MotorConfig(String name) {
            this.name = name;
        }

        public DcMotorEx get(HardwareMap hardwareMap) {
            return hardwareMap.get(DcMotorEx.class, name);
        }

        public DcMotorEx tryGet(HardwareMap hardwareMap) {
            return hardwareMap.tryGet(DcMotorEx.class, name);
        }
    }

    public static final MotorConfig LEFT_FRONT = new MotorConfig("leftFront");
    public static final MotorConfig LEFT_BACK = new MotorConfig("leftBack");
    public static final MotorConfig RIGHT_BACK = new MotorConfig("rightBack");
    public static final MotorConfig RIGHT_FRONT = new MotorConfig("rightFront");
    public static final MotorConfig TURRET = new MotorConfig("turretMotor");
    public static final MotorConfig INTAKE_1 = new MotorConfig("intake1");
    public static final MotorConfig INTAKE_2 = new MotorConfig("intake2");
    public static final MotorConfig SHOOTER = new MotorConfig("shooterMotor");

    public static class Params {
        // IMU orientation
        // TODO: fill in these values based on
        //   see https://ftc-docs.firstinspires.org/en/latest/programming_resources/imu/imu.html?highlight=imu#physical-hub-mounting
        public RevHubOrientationOnRobot.LogoFacingDirection logoFacingDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        public RevHubOrientationOnRobot.UsbFacingDirection usbFacingDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT;

        // drive model parameters
        public double inPerTick = 0.03173214634875743;

        public double lateralInPerTick = 0.030950732446876034;
        public double trackWidthTicks = 820.9124534858705;

        // feedforward parameters (in tick units)
        public double kS = 2.116581578224718;
        public double kV = 0.00348;
        public double kA = 0.00075;

        // hệ số công suất motor cho TeleOp / setDrivePowers (0.8 = giảm 20% để hạn chế sụt pin)
        public double drivePowerScale = 0.8;

        // path profile parameters (in inches)
        public double maxWheelVel = 24;
        public double minProfileAccel = -30;
        public double maxProfileAccel = 50;

        // turn profile parameters (in radians)
        public double maxAngVel = Math.PI; // shared with path
        public double maxAngAccel = Math.PI;

        // path controller gains
        public double axialGain = 0.0;
        public double lateralGain = 0.0;
        public double headingGain = 0.0; // shared with turn

        public double axialVelGain = 0.0;
        public double lateralVelGain = 0.0;
        public double headingVelGain = 0.0; // shared with turn

        // optional reverse trajectory feedback compensation
        public double reverseLateralGain = 0.0;
        public double reverseHeadingGain = 0.0;

        // === Straight-line drift & asymmetry compensation (Stage 07) ===
        // He so can bang toc do tung banh (1.0 = giu nguyen, pham vi an toan 0.85..1.15)
        public double leftFrontTrim = 1.0;
        public double leftBackTrim = 1.0;
        public double rightBackTrim = 1.0;
        public double rightFrontTrim = 1.0;

        // Bu keo lech ngang thuc te (inch lech ngang +y tren moi inch chay tien/lui)
        // Dong bo ca DriveLocalizer lan FollowTrajectoryAction de HolonomicController khong danh nhau voi bu.
        public double forwardLateralDriftRatio = 0.0;
        public double reverseLateralDriftRatio = 0.0;

        // Bu keo xoay goc theo van toc (rad/s bu tren moi in/s chay tien/lui/strafe)
        public double forwardYawTrim = 0.0;
        public double reverseYawTrim = 0.0;
        public double strafeYawTrim = 0.0;

        // Khau tich phan chong lech goc tinh (anti-windup bam thang IMU)
        public double headingIGain = 0.0;

        // Opt-in flag: true de MecanumDrive tu nap file autotune_params.json khi khoi tao.
        // Mac dinh false de tranh ket qua do thu o pit anh huong khi thi dau.
        public boolean useSavedAutoTuneParams = false;
    }

    public static Params PARAMS = new Params();

    public static final class LastControlSample {
        public final Pose2d targetPose;
        public final Pose2d actualPose;
        public final Pose2d poseError;
        public final double maxAbsPower;
        public final double voltage;
        public final boolean reverseLeg;
        public final long timestampNs;

        public LastControlSample(
                Pose2d targetPose,
                Pose2d actualPose,
                Pose2d poseError,
                double maxAbsPower,
                double voltage,
                boolean reverseLeg,
                long timestampNs
        ) {
            this.targetPose = targetPose;
            this.actualPose = actualPose;
            this.poseError = poseError;
            this.maxAbsPower = maxAbsPower;
            this.voltage = voltage;
            this.reverseLeg = reverseLeg;
            this.timestampNs = timestampNs;
        }
    }

    public MecanumKinematics kinematics;

    public TurnConstraints defaultTurnConstraints;
    public VelConstraint defaultVelConstraint;
    public AccelConstraint defaultAccelConstraint;

    public final DcMotorEx leftFront, leftBack, rightBack, rightFront;

    // Optional additional feedback for reverse trajectories on this drive instance.
    public double reverseLateralGain;
    public double reverseHeadingGain;

    private volatile LastControlSample lastControlSample;

    public final VoltageSensor voltageSensor;

    public final LazyImu lazyImu;

    public final Localizer localizer;
    public final LinkedList<Pose2d> poseHistory = new LinkedList<>();

    public final DownsampledWriter estimatedPoseWriter = new DownsampledWriter("ESTIMATED_POSE", 50_000_000);
    public final DownsampledWriter targetPoseWriter = new DownsampledWriter("TARGET_POSE", 50_000_000);
    public final DownsampledWriter driveCommandWriter = new DownsampledWriter("DRIVE_COMMAND", 50_000_000);
    public final DownsampledWriter mecanumCommandWriter = new DownsampledWriter("MECANUM_COMMAND", 50_000_000);

    public class DriveLocalizer implements Localizer {
        public final Encoder leftFront, leftBack, rightBack, rightFront;
        public final IMU imu;

        public int lastLeftFrontPos, lastLeftBackPos, lastRightBackPos, lastRightFrontPos;
        public Rotation2d lastHeading;
        public boolean initialized;
        public Pose2d pose;

        public DriveLocalizer(Pose2d pose) {
            leftFront = new OverflowEncoder(new RawEncoder(MecanumDrive.this.leftFront));
            leftBack = new OverflowEncoder(new RawEncoder(MecanumDrive.this.leftBack));
            rightBack = new OverflowEncoder(new RawEncoder(MecanumDrive.this.rightBack));
            rightFront = new OverflowEncoder(new RawEncoder(MecanumDrive.this.rightFront));

            imu = lazyImu.get();

            // TODO: reverse encoders if needed
            leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
            leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

            this.pose = pose;
        }

        @Override
        public void setPose(Pose2d pose) {
            this.pose = pose;
        }

        @Override
        public Pose2d getPose() {
            return pose;
        }

        @Override
        public PoseVelocity2d update() {
            PositionVelocityPair leftFrontPosVel = leftFront.getPositionAndVelocity();
            PositionVelocityPair leftBackPosVel = leftBack.getPositionAndVelocity();
            PositionVelocityPair rightBackPosVel = rightBack.getPositionAndVelocity();
            PositionVelocityPair rightFrontPosVel = rightFront.getPositionAndVelocity();

            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();

            FlightRecorder.write("MECANUM_LOCALIZER_INPUTS", new MecanumLocalizerInputsMessage(
                    leftFrontPosVel, leftBackPosVel, rightBackPosVel, rightFrontPosVel, angles));

            Rotation2d heading = Rotation2d.exp(angles.getYaw(AngleUnit.RADIANS));

            if (!initialized) {
                initialized = true;

                lastLeftFrontPos = leftFrontPosVel.position;
                lastLeftBackPos = leftBackPosVel.position;
                lastRightBackPos = rightBackPosVel.position;
                lastRightFrontPos = rightFrontPosVel.position;

                lastHeading = heading;

                return new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0);
            }

            double headingDelta = heading.minus(lastHeading);
            Twist2dDual<Time> twist = kinematics.forward(new MecanumKinematics.WheelIncrements<>(
                    new DualNum<Time>(new double[]{
                            (leftFrontPosVel.position - lastLeftFrontPos),
                            leftFrontPosVel.velocity,
                    }).times(PARAMS.inPerTick),
                    new DualNum<Time>(new double[]{
                            (leftBackPosVel.position - lastLeftBackPos),
                            leftBackPosVel.velocity,
                    }).times(PARAMS.inPerTick),
                    new DualNum<Time>(new double[]{
                            (rightBackPosVel.position - lastRightBackPos),
                            rightBackPosVel.velocity,
                    }).times(PARAMS.inPerTick),
                    new DualNum<Time>(new double[]{
                            (rightFrontPosVel.position - lastRightFrontPos),
                            rightFrontPosVel.velocity,
                    }).times(PARAMS.inPerTick)
            ));

            lastLeftFrontPos = leftFrontPosVel.position;
            lastLeftBackPos = leftBackPosVel.position;
            lastRightBackPos = rightBackPosVel.position;
            lastRightFrontPos = rightFrontPosVel.position;

            lastHeading = heading;

            double dx = twist.line.value().x;
            double dy = twist.line.value().y;
            double latDriftRatio = dx >= 0.0
                    ? PARAMS.forwardLateralDriftRatio : PARAMS.reverseLateralDriftRatio;
            double correctedDy = dy + latDriftRatio * dx;

            pose = pose.plus(new Twist2d(
                    new Vector2d(dx, correctedDy),
                    headingDelta
            ));

            PoseVelocity2d rawVel = twist.velocity().value();
            double velDriftRatio = rawVel.linearVel.x >= 0.0
                    ? PARAMS.forwardLateralDriftRatio : PARAMS.reverseLateralDriftRatio;
            return new PoseVelocity2d(
                    new Vector2d(rawVel.linearVel.x, rawVel.linearVel.y + velDriftRatio * rawVel.linearVel.x),
                    rawVel.angVel
            );
        }
    }

    public MecanumDrive(HardwareMap hardwareMap, Pose2d pose) {
        if (PARAMS.useSavedAutoTuneParams) {
            AutoTuneStorage.defaultStorage().loadIntoParamsIfPresent(PARAMS);
        }
        refreshFromParams();

        LynxFirmware.throwIfModulesAreOutdated(hardwareMap);

        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // TODO: make sure your config has motors with these names (or change them)
        //   see https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/index.html
        leftFront = LEFT_FRONT.get(hardwareMap);
        leftBack = LEFT_BACK.get(hardwareMap);
        rightBack = RIGHT_BACK.get(hardwareMap);
        rightFront = RIGHT_FRONT.get(hardwareMap);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Đảo chiều cặp motor bên phải để khớp hệ tọa độ RoadRunner (+x tiến, +y trái, +yaw quay trái)
        // (Nếu bấm tiến mà robot đi lùi thì bỏ REVERSE bên phải và chuyển sang đảo leftFront, leftBack)
        // rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        // rightBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFront.setDirection(DcMotorEx.Direction.REVERSE);
        leftBack.setDirection(DcMotorEx.Direction.REVERSE);
        // TODO: make sure your config has an IMU with this name (can be BNO or BHI)
        //   see https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/index.html
        lazyImu = new LazyHardwareMapImu(hardwareMap, "imu", new RevHubOrientationOnRobot(
                PARAMS.logoFacingDirection, PARAMS.usbFacingDirection));

        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        localizer = new DriveLocalizer(pose);

        FlightRecorder.write("MECANUM_PARAMS", PARAMS);
    }

    public void refreshFromParams() {
        kinematics = new MecanumKinematics(
                PARAMS.inPerTick * PARAMS.trackWidthTicks,
                PARAMS.inPerTick / PARAMS.lateralInPerTick);
        defaultTurnConstraints = new TurnConstraints(
                PARAMS.maxAngVel, -PARAMS.maxAngAccel, PARAMS.maxAngAccel);
        defaultVelConstraint = new MinVelConstraint(Arrays.asList(
                kinematics.new WheelVelConstraint(PARAMS.maxWheelVel),
                new AngularVelConstraint(PARAMS.maxAngVel)
        ));
        defaultAccelConstraint = new ProfileAccelConstraint(
                PARAMS.minProfileAccel, PARAMS.maxProfileAccel);
        reverseLateralGain = PARAMS.reverseLateralGain;
        reverseHeadingGain = PARAMS.reverseHeadingGain;
    }

    public LastControlSample getLastControlSample() {
        return lastControlSample;
    }

    public void clearLastControlSample() {
        lastControlSample = null;
    }

    public void setRawWheelPowers(double lf, double lb, double rb, double rf) {
        leftFront.setPower(lf);
        leftBack.setPower(lb);
        rightBack.setPower(rb);
        rightFront.setPower(rf);
    }

    public void setRawDrivePowers(PoseVelocity2d powers) {
        MecanumKinematics.WheelVelocities<Time> wheelVels = new MecanumKinematics(1).inverse(
                PoseVelocity2dDual.constant(powers, 1));

        double maxPowerMag = 1;
        for (DualNum<Time> power : wheelVels.all()) {
            maxPowerMag = Math.max(maxPowerMag, Math.abs(power.value()));
        }

        leftFront.setPower(wheelVels.leftFront.get(0) / maxPowerMag);
        leftBack.setPower(wheelVels.leftBack.get(0) / maxPowerMag);
        rightBack.setPower(wheelVels.rightBack.get(0) / maxPowerMag);
        rightFront.setPower(wheelVels.rightFront.get(0) / maxPowerMag);
    }

    public void stopMotors() {
        setRawWheelPowers(0.0, 0.0, 0.0, 0.0);
    }

    public void setDrivePowers(PoseVelocity2d powers) {
        MecanumKinematics.WheelVelocities<Time> wheelVels = new MecanumKinematics(1).inverse(
                PoseVelocity2dDual.constant(powers, 1));

        double maxPowerMag = 1;
        for (DualNum<Time> power : wheelVels.all()) {
            maxPowerMag = Math.max(maxPowerMag, Math.abs(power.value()));
        }

        double scale = Math.max(0.0, Math.min(1.0, PARAMS.drivePowerScale));
        leftFront.setPower((wheelVels.leftFront.get(0) / maxPowerMag) * scale);
        leftBack.setPower((wheelVels.leftBack.get(0) / maxPowerMag) * scale);
        rightBack.setPower((wheelVels.rightBack.get(0) / maxPowerMag) * scale);
        rightFront.setPower((wheelVels.rightFront.get(0) / maxPowerMag) * scale);
    }

    public final class FollowTrajectoryAction implements Action {
        public final TimeTrajectory timeTrajectory;
        private double beginTs = -1;
        private double lastT = 0.0;
        private double headingIntegral = 0.0;
        private boolean lastSaturated = false;

        private final double[] xPoints, yPoints;

        public FollowTrajectoryAction(TimeTrajectory t) {
            timeTrajectory = t;

            List<Double> disps = com.acmerobotics.roadrunner.Math.range(
                    0, t.path.length(),
                    Math.max(2, (int) Math.ceil(t.path.length() / 2)));
            xPoints = new double[disps.size()];
            yPoints = new double[disps.size()];
            for (int i = 0; i < disps.size(); i++) {
                Pose2d p = t.path.get(disps.get(i), 1).value();
                xPoints[i] = p.position.x;
                yPoints[i] = p.position.y;
            }
        }

        @Override
        public boolean run(@NonNull TelemetryPacket p) {
            double t;
            if (beginTs < 0) {
                beginTs = Actions.now();
                t = 0;
                lastT = 0;
                headingIntegral = 0.0;
                lastSaturated = false;
            } else {
                t = Actions.now() - beginTs;
            }
            double dt = Math.max(0.0, Math.min(0.1, t - lastT));
            lastT = t;

            if (t >= timeTrajectory.duration) {
                leftFront.setPower(0);
                leftBack.setPower(0);
                rightBack.setPower(0);
                rightFront.setPower(0);

                return false;
            }

            Pose2dDual<Time> txWorldTarget = timeTrajectory.get(t);
            targetPoseWriter.write(new PoseMessage(txWorldTarget.value()));

            PoseVelocity2d robotVelRobot = updatePoseEstimate();
            Pose2d actualPose = localizer.getPose();
            Pose2d error = txWorldTarget.value().minusExp(actualPose);

            double headingErrRad = error.heading.toDouble();
            if (PARAMS.headingIGain > 0.0 && dt > 0.0 && !lastSaturated
                    && Math.abs(headingErrRad) < Math.toRadians(25.0)) {
                headingIntegral = clamp(headingIntegral + headingErrRad * dt, -0.35, 0.35);
            }

            double lateralGain = PARAMS.lateralGain;
            double headingGain = PARAMS.headingGain;
            boolean isReverseLeg = txWorldTarget.value().heading.inverse()
                    .times(txWorldTarget.velocity().value().linearVel).x < 0.0;
            if (isReverseLeg) {
                lateralGain += reverseLateralGain;
                headingGain += reverseHeadingGain;
            }
            PoseVelocity2dDual<Time> command = new HolonomicController(
                    PARAMS.axialGain, lateralGain, headingGain,
                    PARAMS.axialVelGain, PARAMS.lateralVelGain, PARAMS.headingVelGain
            )
                    .compute(txWorldTarget, actualPose, robotVelRobot);

            command = applyDriftCompensation(command, PARAMS.headingIGain * headingIntegral);
            driveCommandWriter.write(new DriveCommandMessage(command));

            MecanumKinematics.WheelVelocities<Time> wheelVels = kinematics.inverse(command);
            double voltage = voltageSensor.getVoltage();

            final MotorFeedforward feedforward = new MotorFeedforward(PARAMS.kS,
                    PARAMS.kV / PARAMS.inPerTick, PARAMS.kA / PARAMS.inPerTick);
            double leftFrontPower = (feedforward.compute(wheelVels.leftFront) / voltage) * clampTrim(PARAMS.leftFrontTrim);
            double leftBackPower = (feedforward.compute(wheelVels.leftBack) / voltage) * clampTrim(PARAMS.leftBackTrim);
            double rightBackPower = (feedforward.compute(wheelVels.rightBack) / voltage) * clampTrim(PARAMS.rightBackTrim);
            double rightFrontPower = (feedforward.compute(wheelVels.rightFront) / voltage) * clampTrim(PARAMS.rightFrontTrim);
            mecanumCommandWriter.write(new MecanumCommandMessage(
                    voltage, leftFrontPower, leftBackPower, rightBackPower, rightFrontPower
            ));

            leftFront.setPower(leftFrontPower);
            leftBack.setPower(leftBackPower);
            rightBack.setPower(rightBackPower);
            rightFront.setPower(rightFrontPower);

            p.put("x", actualPose.position.x);
            p.put("y", actualPose.position.y);
            p.put("heading (deg)", Math.toDegrees(actualPose.heading.toDouble()));

            p.put("xError", error.position.x);
            p.put("yError", error.position.y);
            p.put("headingError (deg)", Math.toDegrees(headingErrRad));

            double maxAbsPower = Math.max(
                    Math.max(Math.abs(leftFrontPower), Math.abs(leftBackPower)),
                    Math.max(Math.abs(rightBackPower), Math.abs(rightFrontPower))
            );
            lastSaturated = maxAbsPower >= 0.98;
            lastControlSample = new LastControlSample(
                    txWorldTarget.value(), actualPose, error, maxAbsPower, voltage, isReverseLeg, System.nanoTime()
            );

            // only draw when active; only one drive action should be active at a time
            Canvas c = p.fieldOverlay();
            drawPoseHistory(c);

            c.setStroke("#4CAF50");
            Drawing.drawRobot(c, txWorldTarget.value());

            c.setStroke("#3F51B5");
            Drawing.drawRobot(c, localizer.getPose());

            c.setStroke("#4CAF50FF");
            c.setStrokeWidth(1);
            c.strokePolyline(xPoints, yPoints);

            return true;
        }

        @Override
        public void preview(Canvas c) {
            c.setStroke("#4CAF507A");
            c.setStrokeWidth(1);
            c.strokePolyline(xPoints, yPoints);
        }
    }

    public final class TurnAction implements Action {
        private final TimeTurn turn;

        private double beginTs = -1;

        public TurnAction(TimeTurn turn) {
            this.turn = turn;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket p) {
            double t;
            if (beginTs < 0) {
                beginTs = Actions.now();
                t = 0;
            } else {
                t = Actions.now() - beginTs;
            }

            if (t >= turn.duration) {
                leftFront.setPower(0);
                leftBack.setPower(0);
                rightBack.setPower(0);
                rightFront.setPower(0);

                return false;
            }

            Pose2dDual<Time> txWorldTarget = turn.get(t);
            targetPoseWriter.write(new PoseMessage(txWorldTarget.value()));

            PoseVelocity2d robotVelRobot = updatePoseEstimate();

            PoseVelocity2dDual<Time> command = new HolonomicController(
                    PARAMS.axialGain, PARAMS.lateralGain, PARAMS.headingGain,
                    PARAMS.axialVelGain, PARAMS.lateralVelGain, PARAMS.headingVelGain
            )
                    .compute(txWorldTarget, localizer.getPose(), robotVelRobot);
            driveCommandWriter.write(new DriveCommandMessage(command));

            MecanumKinematics.WheelVelocities<Time> wheelVels = kinematics.inverse(command);
            double voltage = voltageSensor.getVoltage();
            final MotorFeedforward feedforward = new MotorFeedforward(PARAMS.kS,
                    PARAMS.kV / PARAMS.inPerTick, PARAMS.kA / PARAMS.inPerTick);
            double leftFrontPower = (feedforward.compute(wheelVels.leftFront) / voltage) * clampTrim(PARAMS.leftFrontTrim);
            double leftBackPower = (feedforward.compute(wheelVels.leftBack) / voltage) * clampTrim(PARAMS.leftBackTrim);
            double rightBackPower = (feedforward.compute(wheelVels.rightBack) / voltage) * clampTrim(PARAMS.rightBackTrim);
            double rightFrontPower = (feedforward.compute(wheelVels.rightFront) / voltage) * clampTrim(PARAMS.rightFrontTrim);
            mecanumCommandWriter.write(new MecanumCommandMessage(
                    voltage, leftFrontPower, leftBackPower, rightBackPower, rightFrontPower
            ));

            leftFront.setPower(leftFrontPower);
            leftBack.setPower(leftBackPower);
            rightBack.setPower(rightBackPower);
            rightFront.setPower(rightFrontPower);

            Pose2d actualPose = localizer.getPose();
            Pose2d error = txWorldTarget.value().minusExp(actualPose);
            p.put("headingError (deg)", Math.toDegrees(error.heading.toDouble()));
            double maxAbsPower = Math.max(
                    Math.max(Math.abs(leftFrontPower), Math.abs(leftBackPower)),
                    Math.max(Math.abs(rightBackPower), Math.abs(rightFrontPower))
            );
            lastControlSample = new LastControlSample(
                    txWorldTarget.value(), actualPose, error, maxAbsPower, voltage, false, System.nanoTime()
            );

            Canvas c = p.fieldOverlay();
            drawPoseHistory(c);

            c.setStroke("#4CAF50");
            Drawing.drawRobot(c, txWorldTarget.value());

            c.setStroke("#3F51B5");
            Drawing.drawRobot(c, localizer.getPose());

            c.setStroke("#7C4DFFFF");
            c.fillCircle(turn.beginPose.position.x, turn.beginPose.position.y, 2);

            return true;
        }

        @Override
        public void preview(Canvas c) {
            c.setStroke("#7C4DFF7A");
            c.fillCircle(turn.beginPose.position.x, turn.beginPose.position.y, 2);
        }
    }

    private static PoseVelocity2dDual<Time> applyDriftCompensation(
            PoseVelocity2dDual<Time> command, double headingIBiasRadPerSec) {
        double vx = command.linearVel.x.value();
        double vy = command.linearVel.y.value();
        double latDriftRatio = vx >= 0.0
                ? PARAMS.forwardLateralDriftRatio : PARAMS.reverseLateralDriftRatio;
        double yawBias = (vx >= 0.0 ? PARAMS.forwardYawTrim : PARAMS.reverseYawTrim) * Math.abs(vx)
                + PARAMS.strafeYawTrim * vy
                + headingIBiasRadPerSec;

        if (latDriftRatio == 0.0 && yawBias == 0.0) {
            return command;
        }
        DualNum<Time> compY = subtractScaledDual(command.linearVel.y, command.linearVel.x, latDriftRatio);
        DualNum<Time> compW = addConstantToDual(command.angVel, yawBias);
        return new PoseVelocity2dDual<>(new Vector2dDual<>(command.linearVel.x, compY), compW);
    }

    private static DualNum<Time> subtractScaledDual(DualNum<Time> base, DualNum<Time> term, double scale) {
        int n = Math.min(base.size(), term.size());
        double[] values = new double[n];
        for (int i = 0; i < n; i++) {
            values[i] = base.get(i) - scale * term.get(i);
        }
        return new DualNum<>(values);
    }

    private static DualNum<Time> addConstantToDual(DualNum<Time> dual, double offset) {
        double[] values = new double[dual.size()];
        for (int i = 0; i < values.length; i++) {
            values[i] = dual.get(i);
        }
        if (values.length > 0) {
            values[0] += offset;
        }
        return new DualNum<>(values);
    }

    private static double clampTrim(double trim) {
        return Double.isFinite(trim) ? clamp(trim, 0.85, 1.15) : 1.0;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    public PoseVelocity2d updatePoseEstimate() {
        PoseVelocity2d vel = localizer.update();
        poseHistory.add(localizer.getPose());
        
        while (poseHistory.size() > 100) {
            poseHistory.removeFirst();
        }

        estimatedPoseWriter.write(new PoseMessage(localizer.getPose()));
        
        
        return vel;
    }

    private void drawPoseHistory(Canvas c) {
        double[] xPoints = new double[poseHistory.size()];
        double[] yPoints = new double[poseHistory.size()];

        int i = 0;
        for (Pose2d t : poseHistory) {
            xPoints[i] = t.position.x;
            yPoints[i] = t.position.y;

            i++;
        }

        c.setStrokeWidth(1);
        c.setStroke("#3F51B5");
        c.strokePolyline(xPoints, yPoints);
    }

    public TrajectoryActionBuilder actionBuilder(Pose2d beginPose) {
        return new TrajectoryActionBuilder(
                TurnAction::new,
                FollowTrajectoryAction::new,
                new TrajectoryBuilderParams(
                        1e-6,
                        new ProfileParams(
                                0.25, 0.1, 1e-2
                        )
                ),
                beginPose, 0.0,
                defaultTurnConstraints,
                defaultVelConstraint, defaultAccelConstraint
        );
    }
}
