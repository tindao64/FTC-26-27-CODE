package org.firstinspires.ftc.teamcode.vision;


import android.graphics.Canvas;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.RotatedRect;

import java.util.ArrayList;
import java.util.List;

public class BallDetectionProcessor implements VisionProcessor {
    ColorBlobLocatorProcessor colorBlobLocatorProcessor;
    CameraCalibration cameraCalibration;
    Pose3D cameraPose;
    volatile List<Pose3D> balls = new ArrayList<>();

    public static class Builder {
        private ColorBlobLocatorProcessor colorBlobLocatorProcessor;
        private Pose3D cameraPose;

        /**
         * This TAKES OWNERSHIP and MANAGES the processor, so don't add it
         * as a processor to the vision portal!
         * @param processor the color blob processor, tuned for the ball colors of the camera
         */
        public Builder setBlobProcessor(ColorBlobLocatorProcessor processor) {
            colorBlobLocatorProcessor = processor;
            return this;
        }

        public Builder setCameraPos(Pose3D cameraPoseOnRobot) {
            cameraPose = cameraPoseOnRobot;
            return this;
        }

        public BallDetectionProcessor build() {
            BallDetectionProcessor processor = new BallDetectionProcessor();
            processor.colorBlobLocatorProcessor = colorBlobLocatorProcessor;
            processor.cameraPose = cameraPose;
            return processor;
        }
    }

    public List<Pose3D> getBalls() {
        return balls;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        colorBlobLocatorProcessor.init(width, height, calibration);
        cameraCalibration = calibration;
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        colorBlobLocatorProcessor.processFrame(frame, captureTimeNanos);
        List<ColorBlobLocatorProcessor.Blob> blobs = colorBlobLocatorProcessor.getBlobs();

        // Do this instead of clearing + repopulating, since we need a single atomic
        // update because we run in a separate thread than the user calling getBalls
        List<Pose3D> balls = new ArrayList<>();

        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            RotatedRect boundingBox = blob.getBoxFit();

            Pose3D ballPos = transformPosition(boundingBox);
            if (ballPos == null) {
                continue;
            }

            balls.add(ballPos);
        }

        this.balls = balls;

        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        colorBlobLocatorProcessor.onDrawFrame(canvas, onscreenWidth, onscreenHeight, scaleBmpPxToCanvasPx, scaleCanvasDensity, userContext);
    }



    private Pose3D transformPosition(RotatedRect boundingBox) {
        Point center = boundingBox.center;
        Position cameraPosition = cameraPose.getPosition();
        YawPitchRollAngles cameraOrientation = cameraPose.getOrientation();

        // The 3D (x,y,z) point of intersection, where a ray is projected out of the camera onto the field plane
        float[] planeIntersection = intersectPixelWithPlane(center.x, center.y, cameraPosition.x, cameraPosition.y,
                cameraPosition.z, cameraOrientation.getYaw(AngleUnit.RADIANS), cameraOrientation.getPitch(AngleUnit.RADIANS),
                cameraOrientation.getRoll(AngleUnit.RADIANS));

        if (planeIntersection == null) {
            return null;
        }

        return new Pose3D(
                // preserves distance unit
                new Position(cameraPosition.unit, planeIntersection[0], planeIntersection[1], planeIntersection[2], 0),

                // the ball is a sphere and we also don't really know its orientation
                new YawPitchRollAngles(AngleUnit.DEGREES, 0.0, 0.0, 0.0, 0)
        );
    }





    // Look, i'm not too good at math, so I kind of just asked Claude for the following. If you have questions,
    // ask claude i guess.
    // - Tin

    /** Result is a unit vector in the camera frame (x right, y down, z forward). */
    public float[] pixelToRayDirection(double px, double py) {
        float focalLengthX = cameraCalibration.focalLengthX;
        float focalLengthY = cameraCalibration.focalLengthY;
        float principalPointX = cameraCalibration.principalPointX;
        float principalPointY = cameraCalibration.principalPointY;
        float[] distortionCoefficients = cameraCalibration.distortionCoefficients;

        // Guard against missing intrinsics (documented as 0 when unavailable).
        if (focalLengthX == 0f || focalLengthY == 0f) {
            throw new IllegalStateException("Focal length not available");
        }

        // 1. Pixel -> distorted normalized image coordinates.
        final double xd = (px - principalPointX) / focalLengthX;
        final double yd = (py - principalPointY) / focalLengthY;

        // Coefficients in the order the docs specify.
        final double k1 = distortionCoefficients[0];
        final double k2 = distortionCoefficients[1];
        final double p1 = distortionCoefficients[2];
        final double p2 = distortionCoefficients[3];
        final double k3 = distortionCoefficients[4];
        final double k4 = distortionCoefficients[5];
        final double k5 = distortionCoefficients[6];
        final double k6 = distortionCoefficients[7];

        // 2. Iteratively undistort. Start with the distorted point as the guess.
        double x = xd, y = yd;
        for (int i = 0; i < 10; i++) {
            double r2 = x * x + y * y;
            double r4 = r2 * r2;
            double r6 = r4 * r2;

            double num = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
            double den = 1.0 + k4 * r2 + k5 * r4 + k6 * r6;
            double radial = (den != 0.0) ? num / den : 1.0;

            double dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
            double dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;

            // Invert: xd = x * radial + dx  =>  x = (xd - dx) / radial
            double nx = (xd - dx) / radial;
            double ny = (yd - dy) / radial;

            double err = Math.abs(nx - x) + Math.abs(ny - y);
            x = nx;
            y = ny;
            if (err < 1e-9) break;
        }

        // 3. Build and normalize the ray (z = 1 on the normalized image plane).
        double inv = 1.0 / Math.sqrt(x * x + y * y + 1.0);
        return new float[] { (float) (x * inv), (float) (y * inv), (float) inv };
    }

    /**
     * Intersects the ray through pixel (px, py) with the plane z = 0, given the camera
     * pose as position + yaw/pitch/roll (radians).
     *
     * Plane z is up, and plane is z=0
     * Position xyz is relative to the plane
     * Yaw about Z, pitch about Y, roll about X
     * Angles in radians
     *
     * @return intersection point (x, y, 0) in plane coordinates, or null if none.
     */
    public float[] intersectPixelWithPlane(double px, double py,
                                           double x, double y, double z,
                                           double yaw, double pitch, double roll) {
        // Body-to-plane rotation: R = Rz(yaw) * Ry(pitch) * Rx(roll)
        final double cy = Math.cos(yaw),   sy = Math.sin(yaw);
        final double cp = Math.cos(pitch), sp = Math.sin(pitch);
        final double cr = Math.cos(roll),  sr = Math.sin(roll);

        final double[] r = {
                cy * cp,  cy * sp * sr - sy * cr,  cy * sp * cr + sy * sr,
                sy * cp,  sy * sp * sr + cy * cr,  sy * sp * cr - cy * sr,
                -sp,      cp * sr,                 cp * cr
        };

        // Ray in optical frame (x right, y down, z forward).
        final float[] d = pixelToRayDirection(px, py);

        // Optical -> body axes: body = (cam_z, -cam_x, -cam_y)
        final double bx =  d[2];
        final double by = -d[0];
        final double bz = -d[1];

        // Body -> plane
        final double dx = r[0] * bx + r[1] * by + r[2] * bz;
        final double dy = r[3] * bx + r[4] * by + r[5] * bz;
        final double dz = r[6] * bx + r[7] * by + r[8] * bz;

        // Intersect with z = 0: z + s * dz = 0
        if (Math.abs(dz) < 1e-9) return null;   // parallel
        final double s = -z / dz;
        if (s <= 0.0) return null;              // behind the camera

        return new float[] {
                (float) (x + s * dx),
                (float) (y + s * dy),
                0f
        };
    }
}
