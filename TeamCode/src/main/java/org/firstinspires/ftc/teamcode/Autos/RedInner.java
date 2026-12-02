package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.ApriltagPos;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.RobotConstants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
@Autonomous(name = "Red Inner", group = "Auto")
public class RedInner extends LinearOpMode {
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    private Drivetrain drivetrain;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private Servo turret;
    private DcMotorEx flyWheel1;
    private DcMotorEx flyWheel2;
    private Servo stopper;
    private Servo flowerThing;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    boolean fieldCentric = false;
    private ElapsedTime opModeTimer = new ElapsedTime();
    private boolean streamStarted = false;
    private double camStreamingTime;
    private boolean cameraSettingsApplied = false;
    protected Pose start = p.of(62, 9, 180);
    protected Pose garden = p.of(9, 9, 180);
    protected Pose shoot = p.of(30,10,180);
    protected Pose park = p.of(16, 87, 180);

    protected Path moveGarden(){
        Pose currentPose = follower.pose();
        return line(currentPose, garden).constant(garden);
    }

    protected Path moveShoot(){
        Pose currentPose = follower.pose();
        return line(currentPose, shoot).constant(garden);
    }

    protected Path movePark(){
        Pose currentPose = follower.pose();
        return line(currentPose, park).constant(garden);
    }



    protected void createAutoCommands() {
        schedule(
                parallel(
                    sequential(InitCamera, Aim),
                    sequential( // START MAIN SEQUENCE
                            follow(follower, moveGarden()),
                            follow(follower, moveShoot()),
                            follow(follower, movePark())

                    )
                )
        );
    }



    public void runOpMode() throws InterruptedException {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        createAutoCommands();
        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
        }
    }

    Command InitCamera = Command.build()
            .setStart(() -> {
                // executed on start
            })
            .setExecute(() -> {
                // executed on execute
            })
            .setDone(() -> true)
            .setEnd(endCondition -> {
                // executed on end
            });
    Command Aim = Command.build()
            .setStart(() -> {
                // executed on start
            })
            .setExecute(() -> {
//                for (AprilTagDetection detection : detectedTags) {
//                    if (detection instanceof AprilTagClusterDetection) {
//                        telemetry.addData("TAGS", ((AprilTagClusterDetection) detection).metadata.name);
//                        camRange =  detection.ftcPose.range - 4.31319 - RobotConstants.CAMERA_FORWARD_OFFSET_IN;
//                        bearing = -detection.ftcPose.bearing; //temp change
//                        elevation =  -detection.ftcPose.elevation + RobotConstants.CAMERA_ANGLE;
//
//                        bearing += startingAngle + Math.toDegrees(heading) + (turretPos - 0.5) * (1/RobotConstants.TURRET_TICKS_PER_DEGREE);   // in degrees
//                        bearing = Math.toRadians(bearing);
//                        elevation = Math.toRadians(elevation);
//
//                        if(((AprilTagClusterDetection) detection).metadata.name.equals(targetTagId()[0])){
//                            if(tagA.isFound() && !gamepad2.a){
//                                tagA.update(0.1, xPos, yPos, bearing, elevation, camRange);
//                            }else{
//                                tagA.update(1, xPos, yPos, bearing, elevation, camRange);
//                            }
//                            if(tagA.status() == ApriltagPos.Status.ACTIVE){
//                                tagS.setZ(29);
//                                tagS.setStatus(ApriltagPos.Status.INACTIVE);
//                            }
//                            if(tagA.status() == ApriltagPos.Status.INACTIVE){
//                                tagS.setZ(48);
//                                tagS.setStatus(ApriltagPos.Status.ACTIVE);
//                            }
//                            telemetry.addData("Bearing to goal", detection.ftcPose.bearing);
//
//                            continue;
//                        }
//                        if(((AprilTagClusterDetection) detection).metadata.name.equals(targetTagId()[1])){
//                            if(tagS.isFound() && !gamepad2.a){
//                                tagS.update(0.1, xPos, yPos, bearing, elevation, camRange);
//                            }else{
//                                tagS.update(1, xPos, yPos, bearing, elevation, camRange);
//                            }
//                            if(tagS.status() == ApriltagPos.Status.ACTIVE){
//                                tagA.setZ(29);
//                                tagA.setStatus(ApriltagPos.Status.INACTIVE);
//                            }
//                            if(tagS.status() == ApriltagPos.Status.INACTIVE){
//                                tagA.setZ(48);
//                                tagA.setStatus(ApriltagPos.Status.ACTIVE);
//                            }
//                            continue;
//                        }
//                    }
//                }
//
//                if(tagS.status() == ApriltagPos.Status.ACTIVE){
//                    turretTarget = tagS.findAngle(xPos, yPos);
//                    range = tagS.findRange(xPos, yPos);
//                }else {
//                    turretTarget = tagA.findAngle(xPos, yPos);
//                    range = tagA.findRange(xPos, yPos);
//                }
//
//                turretTarget = turretTarget - startingAngle - Math.toDegrees(heading);
//
//                turretTarget = RobotConstants.TURRET_TICKS_PER_DEGREE * (turretTarget) + 0.5; // convert to encoder ticks + test
//                if (turretTarget > highLimit + (RobotConstants.TURRET_TICKS_PER_DEGREE) * 30.0) { //wrap angle
//                    turretTarget -= 360 * RobotConstants.TURRET_TICKS_PER_DEGREE;
//                } else if (turretTarget < lowLimit - (RobotConstants.TURRET_TICKS_PER_DEGREE) * 30.0) {
//                    turretTarget += 360 * RobotConstants.TURRET_TICKS_PER_DEGREE;
//                }
//
//                // hardware limit
//                turretTarget = Range.clip(turretTarget, lowLimit, highLimit); //(Math.toDegrees(Math.atan(3.5 / range)));


            })
            .setDone(() -> opModeTimer.seconds() > 29.5 || isStopRequested())
            .setEnd(endCondition -> {
                turret.setPosition(0.5);
            });
}