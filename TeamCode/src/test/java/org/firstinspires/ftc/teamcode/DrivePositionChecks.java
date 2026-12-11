package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.lang.reflect.Field;
import java.lang.reflect.Proxy;

public final class DrivePositionChecks {
    private static DcMotorEx motor(int target, int position) {
        return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    if (method.getName().equals("getTargetPosition")) {
                        return target;
                    }
                    if (method.getName().equals("getCurrentPosition")) {
                        return position;
                    }
                    throw new AssertionError("Unexpected motor call: " + method.getName());
                });
    }

    private static void setMotor(RobotControl robot, String name, int target, int position)
            throws ReflectiveOperationException {
        Field field = RobotControl.class.getDeclaredField(name);
        field.setAccessible(true);
        field.set(robot, motor(target, position));
    }

    private static void expect(boolean expected, boolean actual) {
        if (expected != actual) {
            throw new AssertionError("Expected " + expected + ", got " + actual);
        }
    }

    public static void main(String[] args) throws ReflectiveOperationException {
        RobotControl robot = new RobotControl();
        String[] wheels = {"FrontLeftDrive", "FrontRightDrive", "BackLeftDrive", "BackRightDrive"};
        for (String wheel : wheels) {
            setMotor(robot, wheel, 100, 100);
        }
        expect(true, robot.AreDrivePositionsWithinTolerance(0));
        for (String wheel : wheels) {
            setMotor(robot, wheel, 100, 95);
            expect(true, robot.AreDrivePositionsWithinTolerance(5));
            expect(false, robot.AreDrivePositionsWithinTolerance(4));
            setMotor(robot, wheel, -100, -95);
            expect(true, robot.AreDrivePositionsWithinTolerance(5));
            expect(false, robot.AreDrivePositionsWithinTolerance(4));
            setMotor(robot, wheel, 100, 100);
        }
        setMotor(robot, wheels[0], Integer.MIN_VALUE, Integer.MAX_VALUE);
        expect(false, robot.AreDrivePositionsWithinTolerance(Integer.MAX_VALUE));
        try {
            robot.AreDrivePositionsWithinTolerance(-1);
            throw new AssertionError("Negative tolerance must be rejected");
        } catch (IllegalArgumentException expected) {
            // Expected.
        }
    }
}
