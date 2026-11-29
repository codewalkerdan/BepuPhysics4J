package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.constraints.*;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import static com.codewalker.bepu.physics.ConstraintTest.*;
import static org.junit.jupiter.api.Assertions.*;

/** Tests for the axis, twist, swing, line and multi-body constraints. */
class MoreConstraintsTest {
    private static final SpringSettings STIFF = new SpringSettings(30, 1);
    private static final Vector3 NO_GRAVITY = new Vector3();
    private static final MotorSettings STRONG_MOTOR = new MotorSettings(1000, 1e-4f);

    /** Twist angle of B relative to A around the world Z axis (both start with identity orientation). */
    private static float twistAroundZ(Simulation simulation, BodyHandle b) {
        Vector3 x = axis(simulation, b, new Vector3(1, 0, 0));
        return (float) Math.atan2(x.y, x.x);
    }

    @Test
    void linearAxisServoDrivesOffsetAlongAxis() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(5, 1, 0));
        simulation.solver.add(anchor, b, new LinearAxisServo(new Vector3(), new Vector3(), new Vector3(1, 0, 0), 2, STIFF, ServoSettings.createDefault()));
        step(simulation, 240);
        Vector3 position = body(simulation, b).getPose().position;
        assertEquals(2, position.x, 0.01f);
        assertEquals(1, position.y, 0.01f, "other axes are free");
    }

    @Test
    void linearAxisMotorDrivesRelativeVelocity() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(1, 0, 0));
        simulation.solver.add(anchor, b, new LinearAxisMotor(new Vector3(), new Vector3(), new Vector3(1, 0, 0), 1.5f, STRONG_MOTOR));
        step(simulation, 30);
        assertEquals(1.5f, body(simulation, b).getVelocity().linear.x, 0.01f);
    }

    @Test
    void linearAxisLimitStopsAtBothEnds() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(2, 0, 0));
        simulation.solver.add(anchor, b, new LinearAxisLimit(new Vector3(), new Vector3(), new Vector3(1, 0, 0), 1, 3, STIFF));
        // A stiff soft limit stops the body near the bound; the penetration recovery then pushes it back inside the range.
        body(simulation, b).getVelocity().linear.set(4, 0, 0);
        float maximum = -Float.MAX_VALUE;
        for (int i = 0; i < 120; ++i) {
            step(simulation, 1);
            maximum = Math.max(maximum, body(simulation, b).getPose().position.x);
        }
        assertEquals(3, maximum, 0.1f);
        assertTrue(body(simulation, b).getVelocity().linear.x <= 0.01f, "should not keep moving outward");
        body(simulation, b).getVelocity().linear.set(-4, 0, 0);
        float minimum = Float.MAX_VALUE;
        for (int i = 0; i < 120; ++i) {
            step(simulation, 1);
            minimum = Math.min(minimum, body(simulation, b).getPose().position.x);
        }
        assertEquals(1, minimum, 0.1f);
        float x = body(simulation, b).getPose().position.x;
        assertTrue(x > 0.9f && x < 3.1f, "body stays within the range: " + x);
    }

    @Test
    void angularAxisMotorAndGearMotor() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(3, 0, 0));
        simulation.solver.add(anchor, b, new AngularAxisMotor(new Vector3(0, 1, 0), 2, STRONG_MOTOR));
        step(simulation, 30);
        Vector3 w = body(simulation, b).getVelocity().angular;
        assertEquals(-2, w.y, 0.01f);

        Simulation gear = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle driver = kinematicAnchor(gear, new Vector3());
        body(gear, driver).getVelocity().angular.set(0, 2, 0);
        BodyHandle driven = dynamicBox(gear, new Vector3(3, 0, 0));
        gear.solver.add(driver, driven, new AngularAxisGearMotor(new Vector3(0, 1, 0), 0.5f, STRONG_MOTOR));
        step(gear, 30);
        assertEquals(1, body(gear, driven).getVelocity().angular.y, 0.01f);
    }

    @Test
    void swingLimitBoundsTheConeAngle() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3());
        simulation.solver.add(anchor, b, new SwingLimit(new Vector3(0, 1, 0), new Vector3(0, 1, 0), 0.5f, STIFF));
        body(simulation, b).getVelocity().angular.set(3, 0, 0);
        float maximumAngle = 0;
        for (int i = 0; i < 180; ++i) {
            step(simulation, 1);
            maximumAngle = Math.max(maximumAngle, (float) Math.acos(Math.min(1, axis(simulation, b, new Vector3(0, 1, 0)).y)));
        }
        assertTrue(maximumAngle > 0.45f && maximumAngle < 0.6f, "swing angle should be held near 0.5: " + maximumAngle);
        // Twisting around the axis is unaffected.
        body(simulation, b).getVelocity().angular.set(0, 1, 0);
        step(simulation, 10);
        assertEquals(1, body(simulation, b).getVelocity().angular.y, 0.05f);
    }

    @Test
    void twistServoReachesTargetAngle() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(0, 0, 2));
        simulation.solver.add(anchor, b, new TwistServo(Quaternion.identity(), Quaternion.identity(), 1, STIFF, ServoSettings.createDefault()));
        step(simulation, 240);
        assertEquals(1, twistAroundZ(simulation, b), 0.01f);
        // Negative targets work too.
        TwistServo servo = new TwistServo(Quaternion.identity(), Quaternion.identity(), -0.7f, STIFF, ServoSettings.createDefault());
        Simulation other = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle a2 = kinematicAnchor(other, new Vector3());
        BodyHandle b2 = dynamicBox(other, new Vector3());
        other.solver.add(a2, b2, servo);
        step(other, 240);
        assertEquals(-0.7f, twistAroundZ(other, b2), 0.01f);
    }

    @Test
    void twistLimitAndMotor() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3());
        simulation.solver.add(anchor, b, new TwistLimit(Quaternion.identity(), Quaternion.identity(), -0.5f, 0.5f, STIFF));
        body(simulation, b).getVelocity().angular.set(0, 0, 3);
        float maximum = 0;
        for (int i = 0; i < 120; ++i) {
            step(simulation, 1);
            maximum = Math.max(maximum, twistAroundZ(simulation, b));
        }
        assertTrue(maximum > 0.45f && maximum < 0.6f, "twist should stop near the maximum: " + maximum);
        body(simulation, b).getVelocity().angular.set(0, 0, -3);
        float minimum = 0;
        for (int i = 0; i < 120; ++i) {
            step(simulation, 1);
            minimum = Math.min(minimum, twistAroundZ(simulation, b));
        }
        assertTrue(minimum < -0.45f && minimum > -0.6f, "twist should stop near the minimum: " + minimum);

        Simulation motor = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle a2 = kinematicAnchor(motor, new Vector3());
        BodyHandle b2 = dynamicBox(motor, new Vector3());
        motor.solver.add(a2, b2, new TwistMotor(new Vector3(0, 0, 1), new Vector3(0, 0, 1), 2, STRONG_MOTOR));
        step(motor, 30);
        assertEquals(-2, body(motor, b2).getVelocity().angular.z, 0.01f);
    }

    @Test
    void pointOnLineServoPullsAnchorOntoLine() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(3, 2, 1));
        simulation.solver.add(anchor, b, new PointOnLineServo(new Vector3(), new Vector3(), new Vector3(1, 0, 0), STIFF, ServoSettings.createDefault()));
        step(simulation, 240);
        Vector3 position = body(simulation, b).getPose().position;
        assertEquals(0, position.y, 0.01f);
        assertEquals(0, position.z, 0.01f);
        assertEquals(3, position.x, 0.01f, "motion along the line is free");
        // Sliding along the line is still allowed.
        body(simulation, b).getVelocity().linear.set(1, 0, 0);
        step(simulation, 60);
        assertEquals(4, body(simulation, b).getPose().position.x, 0.05f);
    }

    @Test
    void areaConstraintRestoresTriangleArea() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        Vector3 a = new Vector3(0, 0, 0), b = new Vector3(2, 0, 0), c = new Vector3(0, 2, 0);
        AreaConstraint area = new AreaConstraint(a, b, c, STIFF);
        assertEquals(4, area.targetScaledArea, 1e-5f);
        // Start stretched to 1.5x.
        BodyHandle ha = dynamicBox(simulation, a), hb = dynamicBox(simulation, new Vector3(3, 0, 0)), hc = dynamicBox(simulation, new Vector3(0, 3, 0));
        simulation.solver.add(ha, hb, hc, area);
        step(simulation, 240);
        Vector3 pa = body(simulation, ha).getPose().position, pb = body(simulation, hb).getPose().position, pc = body(simulation, hc).getPose().position;
        float scaledArea = new Vector3().cross(new Vector3().sub(pb, pa), new Vector3().sub(pc, pa)).length();
        assertEquals(4, scaledArea, 0.02f);
        assertEquals(1, simulation.solver.countConstraints());
    }

    @Test
    void volumeConstraintRestoresTetrahedronVolume() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        Vector3[] rest = {new Vector3(), new Vector3(2, 0, 0), new Vector3(0, 2, 0), new Vector3(0, 0, 2)};
        VolumeConstraint volume = new VolumeConstraint(rest[0], rest[1], rest[2], rest[3], STIFF);
        assertEquals(8, volume.targetScaledVolume, 1e-5f);
        BodyHandle[] h = new BodyHandle[4];
        for (int i = 0; i < 4; ++i)
            h[i] = dynamicBox(simulation, new Vector3().scale(rest[i], 0.8f));
        simulation.solver.add(h[0], h[1], h[2], h[3], volume);
        step(simulation, 240);
        Vector3 p0 = body(simulation, h[0]).getPose().position;
        Vector3 ab = new Vector3().sub(body(simulation, h[1]).getPose().position, p0);
        Vector3 ac = new Vector3().sub(body(simulation, h[2]).getPose().position, p0);
        Vector3 ad = new Vector3().sub(body(simulation, h[3]).getPose().position, p0);
        assertEquals(8, new Vector3().cross(ab, ac).dot(ad), 0.05f);
    }

    @Test
    void tranche2DescriptionsRoundTrip() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle a = dynamicBox(simulation, new Vector3()), b = dynamicBox(simulation, new Vector3(1, 0, 0)), c = dynamicBox(simulation, new Vector3(0, 1, 0));
        Quaternion basis = Quaternion.createFromAxisAngle(new Vector3(1, 0, 0), 0.3f);
        ConstraintHandle twist = simulation.solver.add(a, b, new TwistLimit(basis, Quaternion.identity(), -0.2f, 0.4f, STIFF));
        TwistLimit readTwist = simulation.solver.getDescription(twist, new TwistLimit());
        assertEquals(0.4f, readTwist.maximumAngle);
        assertEquals(1, Math.abs(Quaternion.dot(readTwist.localBasisA, basis)), 1e-6f);
        ConstraintHandle line = simulation.solver.add(a, b, new PointOnLineServo(new Vector3(1, 2, 3), new Vector3(), new Vector3(0, 0, 1), STIFF, new ServoSettings(4, 1, 9)));
        PointOnLineServo readLine = simulation.solver.getDescription(line, new PointOnLineServo());
        assertEquals(new Vector3(1, 2, 3), readLine.localOffsetA);
        assertEquals(9, readLine.servoSettings.maximumForce);
        ConstraintHandle swing = simulation.solver.add(a, c, new SwingLimit(new Vector3(0, 1, 0), new Vector3(0, 1, 0), 0.25f, STIFF));
        assertEquals(0.25f, simulation.solver.getDescription(swing, new SwingLimit()).getMaximumSwingAngle(), 1e-5f);
        ConstraintHandle area = simulation.solver.add(a, b, c, new AreaConstraint(new Vector3(), new Vector3(1, 0, 0), new Vector3(0, 1, 0), STIFF));
        assertEquals(1, simulation.solver.getDescription(area, new AreaConstraint()).targetScaledArea, 1e-6f);
        // Removing a three-body constraint cleans up every body's constraint list.
        simulation.solver.remove(area);
        assertEquals(1, body(simulation, c).getConstraints().count / 2);
        step(simulation, 10);
    }
}
