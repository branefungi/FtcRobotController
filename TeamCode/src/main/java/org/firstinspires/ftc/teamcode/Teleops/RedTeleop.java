package org.firstinspires.ftc.teamcode.Teleops;

import android.util.Size;

import com.pedropathing.follower.Follower;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.ApriltagPos;
import static org.firstinspires.ftc.teamcode.subsystems.RobotConstants.*;

import org.firstinspires.ftc.teamcode.subsystems.RobotConstants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//import org.firstinspires.ftc.teamcode.subsystems.GoalPos;

import java.util.List;
import java.util.Collections;
import java.util.concurrent.TimeUnit;

@TeleOp(name = "Red Teleop", group = "TeleOp")
public class RedTeleop extends LinearOpMode {
    private double p = FLYWHEEL_P;
    private double f = FLYWHEEL_F;
    private Drivetrain drivetrain;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private Servo turret;
    private DcMotorEx flyWheel1;
    private DcMotorEx flyWheel2;
    private Servo stopper;
    private Servo flowerThing;
    //protected GoalPos goal;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    boolean fieldCentric = false;
    private ElapsedTime opModeTimer = new ElapsedTime();
    private boolean streamStarted = false;
    private double camStreamingTime;
    private boolean cameraSettingsApplied = false;
    double feedPower = 1;

    boolean useWebcam = true;
    boolean isStalled = false;
    boolean isDeadzone = false;
    boolean wasDeadzone = false;
    double intakePower = 0;
    double transferPower = 0;
    double FWTarget1 = 0;
    double FWTarget2 = 0;
    double FWVal1 = 700;
    double FWVal2 = 1000;
    boolean flowerDown = false;
    boolean lbDown = false;
    boolean FWPressed = false;
    double turretTarget = TURRET_CENTER;
    int head = 0;
    //front left = 0
    //front right = 1
    //back left = 2
    //back right = 3

    //forward = 0, 2
    //backwards = 1, 3
    double stopperPos = 0.61;
    double turretPos;
    double FWV1;
    double FWV2;
    boolean idle = false;
    double camRange = 0;
    double bearing = 0;
    double elevation = 0;
    double range = 30;
    protected ApriltagPos tagA;
    protected ApriltagPos tagS;
    private Follower follower;
    private Pose pose;
    private boolean auto = false;
    private boolean a2Press = false;
    private double rangeRA = 30;
    private double rangeRS = 30;
    private double height;
    private double xPos = 0, yPos = 0, heading = 0;
    private double leadK, shootXPos, shootYPos;
    private double headingOffset = 0;
    private final double startingAngle = TURRET_STARTING_ANGLE; // angle from straight forward (counterclockwise in degrees)
    private final double lowLimit = TURRET_MIN_TICKS;
    private final double highLimit = TURRET_MAX_TICKS;
    private ElapsedTime turretTimer = new ElapsedTime();
    private double lastSignificantTarget = TURRET_CENTER;
    private static final double TURRET_SETTLE_MS = 200.0;
    private static final double TURRET_MOVE_THRESHOLD = 0.015;
    private ElapsedTime clickCD = new ElapsedTime();
    PIDFCoefficients fwPID = new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);

    //protected GoalPos createGoal() {return new GoalPos(30, 50, 15.5);} //update

    protected String[] targetTagId() {
        return new String[]{TAG_RA, TAG_RS};
    }

    @Override
    public void runOpMode() {
        tagA = new ApriltagPos(-23, -38, 54);
        tagS = new ApriltagPos(3.5, -35, 28);

        // initializes movement motors
        drivetrain = new Drivetrain(hardwareMap, gamepad1, telemetry, false, fieldCentric);
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0,0,Math.toRadians(0)));

        intake = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR);
        intake.setDirection(DcMotorEx.Direction.FORWARD);

        transfer = hardwareMap.get(DcMotorEx.class, TRANSFER_MOTOR);
        transfer.setDirection(DcMotorEx.Direction.REVERSE);

        flyWheel1 = hardwareMap.get(DcMotorEx.class, FLYWHEEL1);
        flyWheel1.setDirection(DcMotorEx.Direction.REVERSE);
        flyWheel1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        //flyWheel1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flyWheel1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,fwPID);

        flyWheel2 = hardwareMap.get(DcMotorEx.class, FLYWHEEL2);
        flyWheel2.setDirection(DcMotorEx.Direction.REVERSE);
        flyWheel2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        //flyWheel2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flyWheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,fwPID);


        turret = hardwareMap.get(Servo.class, TURRET_MOTOR);
        turret.setDirection(Servo.Direction.REVERSE);
        turret.setPosition(TURRET_CENTER);

        stopper = hardwareMap.get(Servo.class, STOPPER_SERVO);
        stopper.setDirection(Servo.Direction.FORWARD);

        flowerThing = hardwareMap.get(Servo.class, FLOWER_THING);
        flowerThing.setDirection(Servo.Direction.REVERSE);
        flowerThing.setPosition(0.45);

        initWebcam();
        waitForStart();
        opModeTimer.reset();

        clickCD.reset();
        turretTimer.reset();

        while (opModeIsActive()) {
            if (!streamStarted && visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING) {
                camStreamingTime = opModeTimer.milliseconds();
                streamStarted = true;
            }

            if (streamStarted && !cameraSettingsApplied && opModeTimer.milliseconds() > camStreamingTime + 500) {
                cameraSettingsApplied = true;
                cameraControls();
            }

            follower.update();
            pose = follower.pose();
            xPos = pose.x();
            yPos = pose.y();
            heading = pose.heading();
            rangeRA = tagA.findRange(xPos, yPos);
            rangeRS = tagS.findRange(xPos, yPos);

            //new stuff
            /*
            leadK = 0.002 * range + 0.2; //0.0033
            shootXPos = follower.velocity().vx * leadK;
            shootYPos = follower.velocity().vy * leadK;
            Range.clip(leadK, 0, 0.4);
            if(gamepad1.dpad_up || gamepad2.dpad_up){
                headingOffset = heading;
            }
            if(tagA.isFound()){
                range = tagA.findRange(shootXPos + xPos, shootYPos + yPos);
            }
            else if (tagS.isFound()){
                range = tagS.findRange(shootXPos + xPos, shootYPos + yPos);
            }

             */
            //end of new stuff

            turretPos = turret.getPosition();

            FWV1 = -flyWheel1.getVelocity();
            FWV2 = -flyWheel2.getVelocity();
            // set initial values
            if(!auto && !gamepad1.x){
                intakePower = 0;
            }


            // all the movement controls.
            if(!auto){
                drivetrain.Teleop(heading);
            }

            //aiming
            if(visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING){
                // Consume each fresh camera frame, even while the turret settles.
                List<AprilTagDetection> detectedTags = aprilTag.getFreshDetections();
                if (detectedTags == null || turretTimer.milliseconds() < TURRET_SETTLE_MS) {
                    aiming(Collections.emptyList());
                } else {
                    aiming(detectedTags);
                }
                if(!tagA.isFound() && !tagS.isFound() || gamepad2.a){
                    turretTarget = TURRET_CENTER;

                }
            }
//            if(clickCD.seconds() > 0.2){
//                if(gamepad2.dpad_right){
//                    turretTarget += 0.01;
//                    clickCD.reset();
//                } else if (gamepad2.dpad_left) {
//                    turretTarget -= 0.01;
//                    clickCD.reset();
//                }
//            }
            turretTarget = Range.clip(turretTarget, lowLimit, highLimit);
            turret.setPosition(turretTarget);

            // Pause vision-based goal updates after significant turret movement.
            if (Math.abs(turretTarget - lastSignificantTarget) > TURRET_MOVE_THRESHOLD) {
                turretTimer.reset();
                lastSignificantTarget = turretTarget;
            }

            // intake controls
            if(!gamepad1.x) {
                setIntakePower();
            }
            //flower thing

            if(gamepad1.left_bumper && !lbDown){
                flowerDown = !flowerDown;
                lbDown = true;
            }
            if(!gamepad1.left_bumper){
                lbDown = false;
            }
            if(flowerDown) {
                flowerThing.setPosition(0.2);
            }else{
                flowerThing.setPosition(0.45);
            }
            // outtake controls
            //setIdlePower();
            if(!(gamepad1.left_trigger > 0.1 || gamepad1.a)){ // disable if manual intake
                firing();
            }

//            // parking
//            boolean brakeButton = /*gamepad1.x ||*/ (gamepad2.right_trigger > 0.7 && gamepad2.left_trigger > 0.7);
//            if(brakeButton){
//                //brake();
//            }


            // apply final values
            intake.setPower(intakePower);

            if(gamepad1.left_trigger > 0.1 && (transfer.getVelocity() < 20 && transfer.getCurrent(CurrentUnit.AMPS) > 6 || isStalled)){
                transferPower = 0;
                isStalled = true;
            }
            else{
                transferPower = Math.min(intakePower, 0.8);
            }
//            if(clickCD.seconds() > 0.2){
//                if(gamepad2.dpad_up){
//                    p += 5;
//                    clickCD.reset();
//                } else if (gamepad2.dpad_down) {
//                    p -= 5;
//                    clickCD.reset();
//                }else if (gamepad2.dpad_right) {
//                    f += 0.25;
//                    clickCD.reset();
//                }else if (gamepad2.dpad_left) {
//                    f -= 0.25;
//                    clickCD.reset();
//                }
//            }
//            flyWheel1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,new PIDFCoefficients(p, FLYWHEEL_I, FLYWHEEL_D, f));
//            flyWheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,new PIDFCoefficients(p, FLYWHEEL_I, FLYWHEEL_D, f));

            transfer.setPower(transferPower);
            flyWheel1.setVelocity(FWTarget1);
            flyWheel2.setVelocity(FWTarget2);
            stopper.setPosition(stopperPos);

            botTelemetry();




        }
    }






    private void initWebcam() {

        // Create AprilTag processor
        aprilTag = new AprilTagProcessor.Builder()
                .setLensIntrinsics(448.64, 539.04, 320.0, 240.0)
                .build();

        aprilTag.setDecimation(1);

        // Create VisionPortal
        VisionPortal.Builder builder = new VisionPortal.Builder();

        // Connect ThriftyCam
        builder.setCamera(hardwareMap.get(WebcamName.class, WEBCAM));

        // Camera resolution
        builder.setCameraResolution(new Size(640, 480));

        // Use MJPEG for reduced USB bandwidth
        builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);

        // Disable preview to reduce processing overhead
        builder.enableLiveView(false);

        // Add AprilTag processor
        builder.addProcessor(aprilTag);


        // Initialize camera
        visionPortal = builder.build();
    }




    public void cameraControls() {

        ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);

        // Configure exposure
        if (exposureControl != null && exposureControl.isModeSupported(ExposureControl.Mode.Manual)) {
            exposureControl.setMode(ExposureControl.Mode.Manual);
            exposureControl.setExposure(CAMERA_EXPOSURE_MS, TimeUnit.MILLISECONDS);
        }
    }









    public void setIntakePower(){
        if (gamepad1.left_trigger > 0.1) {
            stopperPos = 0.42;
            intakePower = 1;
        } else if(gamepad1.a){
            stopperPos = 0.61;
            intakePower = -0.3;
        }
    }


    public void aiming(List<AprilTagDetection> detectedTags){
        if(gamepad2.x){
            tagS.setZ(28);
            tagS.setStatus(ApriltagPos.Status.INACTIVE);
            tagA.setZ(54);
            tagA.setStatus(ApriltagPos.Status.ACTIVE);
        }
        if(gamepad2.y){
            tagS.setZ(54);
            tagS.setStatus(ApriltagPos.Status.ACTIVE);
            tagA.setZ(28);
            tagA.setStatus(ApriltagPos.Status.INACTIVE);
        }

        // find relevant detections
        for (AprilTagDetection detection : detectedTags) {
            if (detection instanceof AprilTagClusterDetection) {
                camRange =  detection.ftcPose.range - 4.31319 - CAMERA_FORWARD_OFFSET_IN;
                bearing = -detection.ftcPose.bearing;
                elevation =  -detection.ftcPose.elevation + CAMERA_ANGLE;

                bearing += startingAngle + Math.toDegrees(heading) + (turretPos - TURRET_CENTER) * (1/TURRET_TICKS_PER_DEGREE);   // in degrees
                bearing = Math.toRadians(bearing);
                elevation = Math.toRadians(elevation);
                // update if close tag found
                if(((AprilTagClusterDetection) detection).metadata.name.equals(targetTagId()[0])){
                    if(tagA.isFound() && !gamepad2.a){
                        tagA.update(0.1, xPos, yPos, bearing, elevation, camRange);
                    }else{
                        tagA.update(1, xPos, yPos, bearing, elevation, camRange);
                    }
                    if(tagA.status() == ApriltagPos.Status.ACTIVE || gamepad2.x){
                        tagS.setZ(28);
                        tagS.setStatus(ApriltagPos.Status.INACTIVE);
                    }
                    if(tagA.status() == ApriltagPos.Status.INACTIVE || gamepad2.y){
                        tagS.setZ(54);
                        tagS.setStatus(ApriltagPos.Status.ACTIVE);
                    }
                    telemetry.addData("Bearing to goal", detection.ftcPose.bearing);

                    continue;
                }

                // update if far tag found
                if(((AprilTagClusterDetection) detection).metadata.name.equals(targetTagId()[1])){
                    if(tagS.isFound() && !gamepad2.a){
                        tagS.update(0.1, xPos, yPos, bearing, elevation, camRange);
                    }else{
                        tagS.update(1, xPos, yPos, bearing, elevation, camRange);
                    }
                    if(tagS.status() == ApriltagPos.Status.ACTIVE){
                        tagA.setZ(28);
                        tagA.setStatus(ApriltagPos.Status.INACTIVE);
                    }
                    if(tagS.status() == ApriltagPos.Status.INACTIVE){
                        tagA.setZ(54);
                        tagA.setStatus(ApriltagPos.Status.ACTIVE);
                    }
                    continue;
                }
            }
        }

        if(tagS.status() == ApriltagPos.Status.ACTIVE){
            turretTarget = tagS.findAngle(xPos, yPos);
            range = tagS.findRange(xPos, yPos);
        }else {
            turretTarget = tagA.findAngle(xPos, yPos);
            range = tagA.findRange(xPos, yPos);
        }

        turretTarget = turretTarget - startingAngle - Math.toDegrees(heading);

        turretTarget = TURRET_TICKS_PER_DEGREE * (turretTarget) + TURRET_CENTER; // convert to encoder ticks + test
        if (turretTarget > highLimit + (TURRET_TICKS_PER_DEGREE) * 30.0) { //wrap angle
            turretTarget -= 360 * TURRET_TICKS_PER_DEGREE;
        } else if (turretTarget < lowLimit - (TURRET_TICKS_PER_DEGREE) * 30.0) {
            turretTarget += 360 * TURRET_TICKS_PER_DEGREE;
        }

        // hardware limit
        if (turretTarget > highLimit || turretTarget < lowLimit){
            isDeadzone = true;
        }else{
            isDeadzone = false;
            wasDeadzone = false;

        }
        turretTarget = Range.clip(turretTarget, lowLimit, highLimit); //(Math.toDegrees(Math.atan(3.5 / range)));


    }


    public void firing(){
//        if(clickCD.seconds() > 0.2){
//            if(gamepad1.dpad_up){
//                FWVal1 += 10;
//                clickCD.reset();
//            } else if (gamepad1.dpad_down) {
//                FWVal1 -= 10;
//                clickCD.reset();
//            }else if (gamepad1.dpad_right) {
//                FWVal2 += 10;
//                clickCD.reset();
//            }else if (gamepad1.dpad_left) {
//                FWVal2 -= 10;
//                clickCD.reset();
//            }
//        }
//        FWTarget1 = FWVal1;
//        FWTarget2 = FWVal2;

        //FWTarget1 = range * 8 + 700 ;
        //FWTarget2 = range * 8 + 1000 ;
        //regression

        if(false){//range < 15) {
            FWTarget1 = range * 0 + 900 ;
            FWTarget2 = range * 0 + 800;
            feedPower = 1;
        } else {
            // Use shared flywheel regressions from RobotConstants.
            double[] targets = toFWV2(range);
            FWTarget1 = targets[0];
            FWTarget2 = targets[1];
            if(gamepad2.left_bumper && gamepad2.right_bumper){
                FWTarget1 = 700;
                FWTarget2 = 1000;
            }

//           FWTarget1 = 700;
//           FWTarget2 = 1000;
            feedPower = 1;
        }


        if (gamepad1.x) {
            stopperPos = 0.61;  // open
            if(isDeadzone && !wasDeadzone){
                gamepad1.rumble(500);
                wasDeadzone = true;
            }
            isStalled = false;
            //setting target velocity
            if(Math.abs(FWV1) >= Math.abs(FWTarget1) && Math.abs(FWV2) >= Math.abs(FWTarget2)){
                if(stopper.getPosition() <= stopperPos) {
                    intakePower = feedPower; //Math.min(feedPower + 2 * turretTimer.milliseconds(), feedPower + 500);
                }
            }
        } else {
            stopperPos = 0.42; // closed
            if(idle) {
                FWTarget1 *= 0.75;
                FWTarget2 *= 0.75;
            } else{
                FWTarget1 = 0;
                FWTarget2 = 0;
            }
            wasDeadzone = false;
        }
    }

    public void botTelemetry(){
        telemetry.addData("p", p);
        telemetry.addData("f", f);
        telemetry.addData("FWVal 1", FWVal1);
        telemetry.addData("FWVal 2", FWVal2);
        telemetry.addData("range", range);
        telemetry.addData("xPos", xPos);
        telemetry.addData("yPos", yPos);
        telemetry.addData("Range RA", rangeRA);
        telemetry.addData("Range RS", rangeRS);
        telemetry.addData("Audience", tagA);
        telemetry.addData("audience status", tagA.status());
        telemetry.addData("Scoring", tagS);
        telemetry.addData("scoring status", tagS.status());
        telemetry.addData("targetVel1", FWTarget1);
        telemetry.addData("targetVel2", FWTarget2);
        telemetry.addData("speed 1", FWV1);
        telemetry.addData("speed 2", FWV2);
        telemetry.addData("turretPos", turretPos);


        telemetry.addData("intake power", intakePower);
        telemetry.addData("turret target", turretTarget);
        telemetry.addData("Turret Ticks", turret.getPosition());
        telemetry.addData("is Deadzone", isDeadzone);
        telemetry.addData("Turret settling", turretTimer.milliseconds() < TURRET_SETTLE_MS);
        telemetry.addData("Camera State",
                visionPortal.getCameraState());

        telemetry.addData("Camera FPS",
                visionPortal.getFps());

        telemetry.addData("Camera Settings Applied",
                cameraSettingsApplied);

        telemetry.addData("Raw Tag Count",
                aprilTag.getDetections().size());


        telemetry.update();



    }


}
