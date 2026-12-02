package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;

public class ApriltagPos {
    private boolean found;
    private double x;
    private double y;
    private double z;
    private double zLast;
    private double zV;
    private double zVLast;
    public enum Status{
        ACTIVE,
        RISING,
        FALLING,
        INACTIVE,
        NEITHER
    }
    private Status status;

    public ApriltagPos(double X, double Y, double Z) {
        found = false;
        x = X;
        y = Y;
        z = Z;
        zLast = Double.NaN;
        zV = Double.NaN;
        zVLast = Double.NaN;
        status = Status.NEITHER;
    }

    public void setX(double n) {
        x = n;
    }

    public void setY(double n) {
        y = n;
    }

    public void setZ(double n) {
        z = n;
    }

    public void setStatus(Status status){
        this.status = status;
    }

    public boolean isFound(){
        return found;
    }

    public double x() {
        return x;
    }

    public double y() {
        return y;
    }

    public double z(){
        return z;
    }

    public Status status(){
        return status;
    }

//    public void update(double weight, double x, double y, double heading, double elevation) {
//        double cos = Math.cos(heading);
//        double sin = Math.sin(heading);
//        double dot = (a - x) * cos + (b - y) * sin;
//        double a2 = dot * cos + x;
//        double b2 = dot * sin + y;
//        a = (a * weight + a2) / (weight + 1);
//        b = (b * weight + b2) / (weight + 1);
//    }

    public void update(double alpha, double x, double y, double heading, double elevation, double dist){
        double phi = Math.PI/2 - elevation;
        double x2 = x + dist * Math.cos(heading) * Math.sin(phi);
        double y2 = y + dist * Math.sin(heading) * Math.sin(phi);
        double z2 = RobotConstants.CAMERA_HEIGHT + dist * Math.cos(phi);
        if(Double.isFinite(x2) && Double.isFinite(y2) && Double.isFinite(z2)) {
            found = true;
            zLast = z;
            x = x * (1 - alpha) + x2 * alpha;
            y = y * (1 - alpha) + y2 * alpha;
            z = z * (1 - alpha) + z2 * alpha;
        }
        if(found){
            if(z > 48) {
                status = Status.ACTIVE;
            }else if(z < 33){
                status = Status.INACTIVE;
            }else{
                status = Status.NEITHER;
            }
        }
    }

    public double findRange(double X, double Y){
        return Math.sqrt(
                Math.pow(x - X, 2) + Math.pow(y - Y, 2)
        );
    }
    public double findAngle(double X, double Y) {
        return Math.toDegrees(Math.atan2((y - Y), (x - X)));
    }

    @NonNull
    public String toString() {
        return "(" + Math.round(x * 100)/100.0 + "," + Math.round(y * 100)/100.0 + "," + Math.round(z * 100)/100.0 + ")";
    }
}