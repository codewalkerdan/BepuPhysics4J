package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.demos.SubgroupCollisionFilter;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyReference;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.ConstraintHandle;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.Compound;
import com.codewalker.bepu.physics.collidables.CompoundBuilder;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.AngularAxisMotor;
import com.codewalker.bepu.physics.constraints.AngularHinge;
import com.codewalker.bepu.physics.constraints.LinearAxisServo;
import com.codewalker.bepu.physics.constraints.MotorSettings;
import com.codewalker.bepu.physics.constraints.PointOnLineServo;
import com.codewalker.bepu.physics.constraints.ServoSettings;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Cars on a terrain with a race track: the player drives one (WASD, Shift boost, B brake) while AI cars race around
 * the track. Port of bepu's CarDemo (SimpleCar, SimpleCarController, RaceTrack, CarCallbacks), scaled down (a 129
 * rather than 257 vertex wide terrain, 96 rather than 384 AI cars) to suit the demo renderers.
 * <p>
 * Each car is a compound body and four cylinder wheels. A wheel hangs on a {@link LinearAxisServo} spring (the
 * suspension) and a {@link PointOnLineServo} (keeps it on the suspension line), turns through an {@link AngularHinge}
 * (whose axis the steering rotates) and is driven or braked by an {@link AngularAxisMotor}. Body and wheels share a
 * collision group so they don't collide with each other.
 * <p>
 * C switches to a free camera; the player's car then drives itself like the AI cars. Unlike bepu's demo, a car left on
 * its side or roof for three seconds is set back on its wheels.
 */
public final class VehicleScene extends DemoScene {
    private static final int AI_COUNT = 96;
    private static final int PLANE_WIDTH = 129;
    private static final float PLANE_SCALE = 3;

    /** Per body friction and collision filter (port of CarBodyProperties). */
    record CarBodyProperties(SubgroupCollisionFilter filter, float friction) {
    }

    /** Port of CarCallbacks: car parts don't collide with their own car; friction comes from the bodies. */
    static final class CarCallbacks implements INarrowPhaseCallbacks {
        final CollidableProperty<CarBodyProperties> properties = new CollidableProperty<>();
        private final SpringSettings contactSprings = new SpringSettings(30, 1);

        @Override
        public void initialize(Simulation simulation) {
            properties.initialize(simulation);
        }

        @Override
        public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
            // Two statics never pair, and pairs are ordered so a static is always b.
            if (b.mobility() != CollidableMobility.STATIC) {
                CarBodyProperties propertiesA = properties.get(a.bodyHandle()), propertiesB = properties.get(b.bodyHandle());
                // Bodies without properties (the demos' projectiles) collide with everything.
                if (propertiesA != null && propertiesB != null && !SubgroupCollisionFilter.allowCollision(propertiesA.filter, propertiesB.filter))
                    return false;
            }
            return a.mobility() == CollidableMobility.DYNAMIC || b.mobility() == CollidableMobility.DYNAMIC;
        }

        @Override
        public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
            float friction = friction(pair.a());
            // If two bodies collide, average their friction.
            if (pair.b().mobility() != CollidableMobility.STATIC)
                friction = (friction + friction(pair.b())) * 0.5f;
            pairMaterial.set(friction, 2f, contactSprings);
            return true;
        }

        private float friction(CollidableReference collidable) {
            CarBodyProperties p = properties.get(collidable.bodyHandle());
            return p == null ? 1 : p.friction;
        }
    }

    /** Port of WheelHandles. */
    record WheelHandles(BodyHandle wheel, ConstraintHandle suspensionSpring, ConstraintHandle suspensionTrack, ConstraintHandle hinge, ConstraintHandle motor) {
    }

    /** Port of SimpleCar: a body, four wheels and the constraints holding them. */
    static final class SimpleCar {
        BodyHandle body;
        WheelHandles frontLeftWheel, frontRightWheel, backLeftWheel, backRightWheel;
        /** Wheel poses relative to the body (back left, back right, front left, front right), for {@link #reset}. */
        final RigidPose[] localWheelPoses = new RigidPose[4];
        private final Vector3 suspensionDirection = new Vector3();
        private AngularHinge hingeDescription;

        void steer(Simulation simulation, WheelHandles wheel, float angle) {
            Matrix3x3 rotation = Matrix3x3.createFromAxisAngle(suspensionDirection, -angle, new Matrix3x3());
            AngularHinge steeredHinge = new AngularHinge(Matrix3x3.transform(hingeDescription.localHingeAxisA, rotation, new Vector3()),
                    hingeDescription.localHingeAxisB, hingeDescription.springSettings);
            simulation.solver.applyDescription(wheel.hinge, steeredHinge);
        }

        void setSpeed(Simulation simulation, WheelHandles wheel, float speed, float maximumForce) {
            simulation.solver.applyDescription(wheel.motor, new AngularAxisMotor(new Vector3(0, -1, 0), speed, new MotorSettings(maximumForce, 1e-6f)));
        }

        static WheelHandles createWheel(Simulation simulation, CollidableProperty<CarBodyProperties> properties, RigidPose bodyPose, TypedIndex wheelShape,
                                        BodyInertia wheelInertia, float wheelFriction, BodyHandle bodyHandle, SubgroupCollisionFilter bodyFilter,
                                        Vector3 bodyToWheelSuspension, Vector3 suspensionDirection, float suspensionLength, AngularHinge hingeDescription,
                                        SpringSettings suspensionSettings, Quaternion localWheelOrientation) {
            RigidPose wheelPose = new RigidPose();
            Vector3 localWheelPosition = bodyToWheelSuspension.copy().addScaled(suspensionDirection, suspensionLength);
            Quaternion.transform(localWheelPosition, bodyPose.orientation, wheelPose.position).add(bodyPose.position);
            Quaternion.concatenate(localWheelOrientation, bodyPose.orientation, wheelPose.orientation);
            BodyHandle wheel = simulation.bodies.add(BodyDescription.createDynamic(wheelPose, wheelInertia, new CollidableDescription(wheelShape, 0.5f),
                    new BodyActivityDescription(0.01f)));
            ConstraintHandle spring = simulation.solver.add(bodyHandle, wheel, new LinearAxisServo(bodyToWheelSuspension, new Vector3(), suspensionDirection,
                    suspensionLength, suspensionSettings, ServoSettings.createDefault()));
            ConstraintHandle track = simulation.solver.add(bodyHandle, wheel, new PointOnLineServo(bodyToWheelSuspension, new Vector3(), suspensionDirection,
                    new SpringSettings(30, 1), ServoSettings.createDefault()));
            // Braking and acceleration are the same motor. It is, after all, a simple car.
            ConstraintHandle motor = simulation.solver.add(wheel, bodyHandle, new AngularAxisMotor(new Vector3(0, 1, 0), 0, new MotorSettings()));
            ConstraintHandle hinge = simulation.solver.add(bodyHandle, wheel, hingeDescription);
            // The filter test only looks one way, so make the non-colliding relationship symmetric.
            SubgroupCollisionFilter wheelFilter = new SubgroupCollisionFilter(bodyHandle.value(), 1);
            SubgroupCollisionFilter.disableCollision(wheelFilter, bodyFilter);
            properties.set(wheel, new CarBodyProperties(wheelFilter, wheelFriction));
            return new WheelHandles(wheel, spring, track, hinge, motor);
        }

        /** Puts the car (body and wheels) at the pose, at rest. */
        void reset(Simulation simulation, RigidPose pose) {
            WheelHandles[] wheels = {backLeftWheel, backRightWheel, frontLeftWheel, frontRightWheel};
            place(simulation, body, pose);
            RigidPose wheelPose = new RigidPose();
            for (int i = 0; i < 4; ++i) {
                Quaternion.transform(localWheelPoses[i].position, pose.orientation, wheelPose.position).add(pose.position);
                Quaternion.concatenate(localWheelPoses[i].orientation, pose.orientation, wheelPose.orientation);
                place(simulation, wheels[i].wheel, wheelPose);
            }
        }

        private static void place(Simulation simulation, BodyHandle handle, RigidPose pose) {
            simulation.awakener.awakenBody(handle);
            BodyReference reference = simulation.bodies.getBodyReference(handle);
            reference.getPose().set(pose);
            reference.getVelocity().linear.setZero();
            reference.getVelocity().angular.setZero();
        }

        static SimpleCar create(Simulation simulation, CollidableProperty<CarBodyProperties> properties, RigidPose pose, TypedIndex bodyShape,
                                BodyInertia bodyInertia, float bodyFriction, TypedIndex wheelShape, BodyInertia wheelInertia, float wheelFriction,
                                Vector3 bodyToFrontLeftSuspension, Vector3 bodyToFrontRightSuspension, Vector3 bodyToBackLeftSuspension,
                                Vector3 bodyToBackRightSuspension, Vector3 suspensionDirection, float suspensionLength, SpringSettings suspensionSettings,
                                Quaternion localWheelOrientation) {
            SimpleCar car = new SimpleCar();
            car.body = simulation.bodies.add(BodyDescription.createDynamic(pose, bodyInertia, new CollidableDescription(bodyShape, 0.5f),
                    new BodyActivityDescription(0.01f)));
            SubgroupCollisionFilter bodyFilter = new SubgroupCollisionFilter(car.body.value(), 0);
            properties.set(car.body, new CarBodyProperties(bodyFilter, bodyFriction));
            Vector3 wheelAxis = Quaternion.transformUnitY(localWheelOrientation, new Vector3());
            car.hingeDescription = new AngularHinge(wheelAxis, new Vector3(0, 1, 0), new SpringSettings(30, 1));
            car.suspensionDirection.set(suspensionDirection);
            Vector3[] suspensions = {bodyToBackLeftSuspension, bodyToBackRightSuspension, bodyToFrontLeftSuspension, bodyToFrontRightSuspension};
            for (int i = 0; i < 4; ++i)
                car.localWheelPoses[i] = new RigidPose(suspensions[i].copy().addScaled(suspensionDirection, suspensionLength), localWheelOrientation.copy());
            car.backLeftWheel = createWheel(simulation, properties, pose, wheelShape, wheelInertia, wheelFriction, car.body, bodyFilter, bodyToBackLeftSuspension,
                    suspensionDirection, suspensionLength, car.hingeDescription, suspensionSettings, localWheelOrientation);
            car.backRightWheel = createWheel(simulation, properties, pose, wheelShape, wheelInertia, wheelFriction, car.body, bodyFilter, bodyToBackRightSuspension,
                    suspensionDirection, suspensionLength, car.hingeDescription, suspensionSettings, localWheelOrientation);
            car.frontLeftWheel = createWheel(simulation, properties, pose, wheelShape, wheelInertia, wheelFriction, car.body, bodyFilter, bodyToFrontLeftSuspension,
                    suspensionDirection, suspensionLength, car.hingeDescription, suspensionSettings, localWheelOrientation);
            car.frontRightWheel = createWheel(simulation, properties, pose, wheelShape, wheelInertia, wheelFriction, car.body, bodyFilter, bodyToFrontRightSuspension,
                    suspensionDirection, suspensionLength, car.hingeDescription, suspensionSettings, localWheelOrientation);
            return car;
        }
    }

    /** Port of SimpleCarController: eases steering toward a target and sets the wheel motors. */
    static final class SimpleCarController {
        final SimpleCar car;
        float steeringAngle;
        final float steeringSpeed, maximumSteeringAngle;
        final float forwardSpeed, forwardForce, zoomMultiplier, backwardSpeed, backwardForce, idleForce, brakeForce;
        final float wheelBaseLength, wheelBaseWidth, ackermanSteering;
        /** Seconds the car has spent tipped over; see {@link #resetIfTipped}. */
        float tippedTime;
        // The previous targets, so constraints (which wake the car) only change when the targets do.
        private float previousTargetSpeed, previousTargetForce;

        SimpleCarController(SimpleCar car, float forwardSpeed, float forwardForce, float zoomMultiplier, float backwardSpeed, float backwardForce,
                            float idleForce, float brakeForce, float steeringSpeed, float maximumSteeringAngle, float wheelBaseLength,
                            float wheelBaseWidth, float ackermanSteering) {
            this.car = car;
            this.forwardSpeed = forwardSpeed;
            this.forwardForce = forwardForce;
            this.zoomMultiplier = zoomMultiplier;
            this.backwardSpeed = backwardSpeed;
            this.backwardForce = backwardForce;
            this.idleForce = idleForce;
            this.brakeForce = brakeForce;
            this.steeringSpeed = steeringSpeed;
            this.maximumSteeringAngle = maximumSteeringAngle;
            this.wheelBaseLength = wheelBaseLength;
            this.wheelBaseWidth = wheelBaseWidth;
            this.ackermanSteering = ackermanSteering;
        }

        void update(Simulation simulation, float dt, float targetSteeringAngle, float targetSpeedFraction, boolean zoom, boolean brake) {
            float maximumChange = steeringSpeed * dt;
            float steeringAngleChange = Math.min(maximumChange, Math.max(-maximumChange, targetSteeringAngle - steeringAngle));
            float previousSteeringAngle = steeringAngle;
            steeringAngle = Math.min(maximumSteeringAngle, Math.max(-maximumSteeringAngle, steeringAngle + steeringAngleChange));
            if (steeringAngle != previousSteeringAngle) {
                float leftSteeringAngle, rightSteeringAngle;
                float steeringAngleAbs = Math.abs(steeringAngle);
                if (ackermanSteering > 0 && steeringAngleAbs > 1e-6f) {
                    // Ackermann steering: the inner wheel turns more, so both wheels circle the same point.
                    float turnRadius = Math.abs(wheelBaseLength * (float) StrictMath.tan(Math.PI * 0.5 - steeringAngleAbs));
                    float wheelBaseHalfWidth = wheelBaseWidth * 0.5f;
                    float inner = (float) StrictMath.atan(wheelBaseLength / (turnRadius - wheelBaseHalfWidth));
                    float outer = (float) StrictMath.atan(wheelBaseLength / (turnRadius + wheelBaseHalfWidth));
                    if (steeringAngle > 0) {
                        rightSteeringAngle = steeringAngle + (inner - steeringAngleAbs) * ackermanSteering;
                        leftSteeringAngle = steeringAngle + (outer - steeringAngleAbs) * ackermanSteering;
                    } else {
                        rightSteeringAngle = steeringAngle - (outer - steeringAngleAbs) * ackermanSteering;
                        leftSteeringAngle = steeringAngle - (inner - steeringAngleAbs) * ackermanSteering;
                    }
                } else {
                    leftSteeringAngle = steeringAngle;
                    rightSteeringAngle = steeringAngle;
                }
                car.steer(simulation, car.frontLeftWheel, leftSteeringAngle);
                car.steer(simulation, car.frontRightWheel, rightSteeringAngle);
            }
            float newTargetSpeed, newTargetForce;
            boolean allWheels;
            if (brake) {
                newTargetSpeed = 0;
                newTargetForce = brakeForce;
                allWheels = true;
            } else if (targetSpeedFraction > 0) {
                newTargetForce = zoom ? forwardForce * zoomMultiplier : forwardForce;
                newTargetSpeed = targetSpeedFraction * (zoom ? forwardSpeed * zoomMultiplier : forwardSpeed);
                allWheels = false;
            } else if (targetSpeedFraction < 0) {
                newTargetForce = zoom ? backwardForce * zoomMultiplier : backwardForce;
                newTargetSpeed = targetSpeedFraction * (zoom ? backwardSpeed * zoomMultiplier : backwardSpeed);
                allWheels = false;
            } else {
                newTargetForce = idleForce;
                newTargetSpeed = 0;
                allWheels = true;
            }
            if (previousTargetSpeed != newTargetSpeed || previousTargetForce != newTargetForce) {
                previousTargetSpeed = newTargetSpeed;
                previousTargetForce = newTargetForce;
                car.setSpeed(simulation, car.frontLeftWheel, newTargetSpeed, newTargetForce);
                car.setSpeed(simulation, car.frontRightWheel, newTargetSpeed, newTargetForce);
                // Front wheel drive; all four brake.
                car.setSpeed(simulation, car.backLeftWheel, allWheels ? newTargetSpeed : 0, allWheels ? newTargetForce : 0);
                car.setSpeed(simulation, car.backRightWheel, allWheels ? newTargetSpeed : 0, allWheels ? newTargetForce : 0);
            }
        }
    }

    /**
     * Port of RaceTrack: four circles of radius {@code quadrantRadius} around (+-r, +-r), touching each other, driven
     * in alternating directions so the track is a continuous loop through the touching points.
     */
    static final class RaceTrack {
        final float quadrantRadius;

        RaceTrack(float quadrantRadius) {
            this.quadrantRadius = quadrantRadius;
        }

        /** Writes the closest point on the lane at {@code laneOffset} into result[0..1] and the driving direction into result[2..3]. */
        void getClosestPoint(float x, float z, float laneOffset, float[] result) {
            float centerX = x < 0 ? -quadrantRadius : quadrantRadius, centerZ = z < 0 ? -quadrantRadius : quadrantRadius;
            float toPointX = x - centerX, toPointZ = z - centerZ;
            float distance = (float) Math.sqrt(toPointX * toPointX + toPointZ * toPointZ);
            boolean on01Or10 = x * z < 0;
            float signedLaneOffset = on01Or10 ? -laneOffset : laneOffset;
            float directionX, directionZ;
            if (distance > 0) {
                directionX = toPointX / distance;
                directionZ = toPointZ / distance;
            } else {
                directionX = quadrantRadius + signedLaneOffset;
                directionZ = 0;
            }
            result[0] = centerX + (quadrantRadius + signedLaneOffset) * directionX;
            result[1] = centerZ + (quadrantRadius + signedLaneOffset) * directionZ;
            // Perpendicular to the radius, clockwise or not depending on the quadrant.
            result[2] = on01Or10 ? directionZ : -directionZ;
            result[3] = on01Or10 ? -directionX : directionX;
        }

        float getDistance(float x, float z) {
            float[] closest = new float[4];
            getClosestPoint(x, z, 0, closest);
            float dx = closest[0] - x, dz = closest[1] - z;
            return (float) Math.sqrt(dx * dx + dz * dz);
        }
    }

    private record AIController(SimpleCarController controller, float laneOffset) {
    }

    private final CarCallbacks callbacks = new CarCallbacks();
    private SimpleCarController playerController;
    private AIController playerAutopilot;
    private final List<AIController> aiControllers = new ArrayList<>();
    private RaceTrack raceTrack;
    private boolean playerControlActive = true;

    @Override
    public String name() {
        return "Vehicles";
    }

    @Override
    public String controlsText() {
        return playerControlActive ? "Driving: WASD steer/throttle, Shift boost, B brake, C free camera"
                : "Free camera (your car drives itself): C to drive again";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 12, -8);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 8, 2);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(callbacks, new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(6, 1));
    }

    /** The scene's simulation, for the follow camera (asked for between steps). */
    private Simulation simulation;

    @Override
    public void initialize(Simulation simulation) {
        this.simulation = simulation;
        CompoundBuilder builder = new CompoundBuilder(simulation.shapes);
        builder.add(new Box(1.85f, 0.7f, 4.73f), new RigidPose(), 10);
        builder.add(new Box(1.85f, 0.6f, 2.5f), new RigidPose(new Vector3(0, 0.65f, -0.35f)), 0.5f);
        CompoundBuilder.Result body = builder.buildDynamicCompound();
        TypedIndex bodyShape = simulation.shapes.add(new Compound(body.children));
        Cylinder wheel = new Cylinder(0.4f, 0.18f);
        BodyInertia wheelInertia = wheel.computeInertia(0.25f);
        TypedIndex wheelShape = simulation.shapes.add(wheel);

        final float x = 0.9f, y = -0.1f, frontZ = 1.7f, backZ = -1.7f;
        final float wheelBaseWidth = x * 2, wheelBaseLength = frontZ - backZ;
        Quaternion wheelOrientation = Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI * 0.5f);
        CollidableProperty<CarBodyProperties> properties = callbacks.properties;

        playerController = new SimpleCarController(SimpleCar.create(simulation, properties, new RigidPose(new Vector3(0, 10, 0)), bodyShape, body.inertia,
                0.35f, wheelShape, wheelInertia, 1f, new Vector3(-x, y, frontZ), new Vector3(x, y, frontZ), new Vector3(-x, y, backZ),
                new Vector3(x, y, backZ), new Vector3(0, -1, 0), 0.25f, new SpringSettings(5, 0.7f), wheelOrientation),
                75, 6, 2, 30, 4, 0.25f, 7, 1.5f, (float) Math.PI * 0.23f, wheelBaseLength, wheelBaseWidth, 1);
        playerAutopilot = new AIController(playerController, 0);

        raceTrack = new RaceTrack((PLANE_WIDTH - 32) * PLANE_SCALE * 0.25f);
        Random random = new Random(5);
        float r = raceTrack.quadrantRadius;

        // Building-ish landmarks in the middle of each of the four track loops.
        for (int i = 0; i < 4; ++i) {
            Vector3 landmarkCenter = new Vector3((i & 1) * r * 2 - r, -20, (i & 2) * r - r);
            Vector3 landmarkMin = landmarkCenter.copy().sub(new Vector3(r * 0.5f, 0, r * 0.5f));
            for (int j = 0; j < 12; ++j) {
                Box building = new Box(6 + random.nextFloat() * 8, 15 + random.nextFloat() * 20, 6 + random.nextFloat() * 8);
                Vector3 position = new Vector3(landmarkMin.x + r * random.nextFloat(), landmarkMin.y + building.halfHeight, landmarkMin.z + r * random.nextFloat());
                simulation.statics.add(new StaticDescription(position,
                        Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), random.nextFloat() * (float) Math.PI), simulation.shapes.add(building)));
            }
        }

        // AI cars dropped over the terrain; slightly handicapped (slower, less backward speed) compared to the player.
        float spawnHalfWidth = PLANE_WIDTH * PLANE_SCALE * 0.45f;
        for (int i = 0; i < AI_COUNT; ++i) {
            Vector3 position = new Vector3(-spawnHalfWidth + 2 * spawnHalfWidth * random.nextFloat(), 10 + 15 * random.nextFloat(),
                    -spawnHalfWidth + 2 * spawnHalfWidth * random.nextFloat());
            Quaternion orientation = Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), random.nextFloat() * (float) Math.PI * 2);
            SimpleCarController controller = new SimpleCarController(SimpleCar.create(simulation, properties, new RigidPose(position, orientation), bodyShape,
                    body.inertia, 0.5f, wheelShape, wheelInertia, 2f, new Vector3(-x, y, frontZ), new Vector3(x, y, frontZ), new Vector3(-x, y, backZ),
                    new Vector3(x, y, backZ), new Vector3(0, -1, 0), 0.25f, new SpringSettings(5, 0.7f), wheelOrientation),
                    50, 5, 2, 10, 4, 0.25f, 7, 1.5f, (float) Math.PI * 0.23f, wheelBaseLength, wheelBaseWidth, 1);
            aiControllers.add(new AIController(controller, random.nextFloat() * 20 - 10));
        }

        simulation.statics.add(new StaticDescription(new Vector3(0, -15, 0), Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), (float) Math.PI / 2),
                simulation.shapes.add(createTerrain())));
    }

    /** Port of the demo's deformed plane: layered sine hills, a sunken race track and walls ramping up at the edges. */
    private Mesh createTerrain() {
        float offset = (1 - PLANE_WIDTH) * PLANE_SCALE * 0.5f;
        Vector3[] vertices = new Vector3[PLANE_WIDTH * PLANE_WIDTH];
        for (int vX = 0; vX < PLANE_WIDTH; ++vX) {
            for (int vY = 0; vY < PLANE_WIDTH; ++vY) {
                float octave0 = (sin((vX + 5f) * 0.05f) + sin((vY + 11) * 0.05f)) * 1.8f;
                float octave1 = (sin((vX + 17) * 0.15f) + sin((vY + 19) * 0.15f)) * 0.9f;
                float octave2 = (sin((vX + 37) * 0.35f) + sin((vY + 93) * 0.35f)) * 0.4f;
                float octave3 = (sin((vX + 53) * 0.65f) + sin((vY + 47) * 0.65f)) * 0.2f;
                float octave4 = (sin((vX + 67) * 1.50f) + sin((vY + 13) * 1.5f)) * 0.125f;
                int distanceToEdge = PLANE_WIDTH / 2 - Math.max(Math.abs(vX - PLANE_WIDTH / 2), Math.abs(vY - PLANE_WIDTH / 2));
                float edgeRamp = 25f / (distanceToEdge + 1);
                float terrainHeight = octave0 + octave1 + octave2 + octave3 + octave4;
                float px = vX * PLANE_SCALE + offset, pz = vY * PLANE_SCALE + offset;
                float distanceToTrack = raceTrack.getDistance(px, pz);
                float trackWeight = Math.min(1f, 3f / (distanceToTrack * 0.1f + 1f));
                float height = trackWeight * -10f + terrainHeight * (1 - trackWeight);
                vertices[PLANE_WIDTH * vY + vX] = new Vector3(px, height + edgeRamp, pz);
            }
        }
        int quads = PLANE_WIDTH - 1;
        Triangle[] triangles = new Triangle[quads * quads * 2];
        for (int i = 0; i < quads; ++i) {
            for (int j = 0; j < quads; ++j) {
                int t = (j * quads + i) * 2;
                Vector3 v00 = vertices[PLANE_WIDTH * j + i], v01 = vertices[PLANE_WIDTH * j + i + 1];
                Vector3 v10 = vertices[PLANE_WIDTH * (j + 1) + i], v11 = vertices[PLANE_WIDTH * (j + 1) + i + 1];
                triangles[t] = new Triangle(v00, v01, v10);
                triangles[t + 1] = new Triangle(v01, v11, v10);
            }
        }
        return new Mesh(triangles, new Vector3(1, 1, 1));
    }

    private static float sin(float value) {
        return (float) StrictMath.sin(value);
    }

    /** Sets a car that has been on its side or roof for three seconds back on its wheels, facing the same way. */
    private void resetIfTipped(Simulation simulation, SimpleCarController controller, float dt) {
        RigidPose pose = simulation.bodies.getBodyReference(controller.car.body).getPose();
        Quaternion.transformUnitY(pose.orientation, carY);
        controller.tippedTime = carY.y < 0.4f ? controller.tippedTime + dt : 0;
        if (controller.tippedTime < 3)
            return;
        controller.tippedTime = 0;
        Quaternion.transformUnitZ(pose.orientation, carZ);
        float yaw = (float) StrictMath.atan2(carZ.x, carZ.z);
        controller.car.reset(simulation, new RigidPose(pose.position.copy().add(0, 2, 0), Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), yaw)));
    }

    private final float[] trackPoint = new float[4];
    private final Vector3 carX = new Vector3(), carY = new Vector3(), carZ = new Vector3();

    @Override
    public void update(Simulation simulation, float dt) {
        if (playerControlActive) {
            float steering = (input.left ? 1 : 0) - (input.right ? 1 : 0);
            float targetSpeedFraction = input.forward ? 1 : input.backward ? -1 : 0;
            playerController.update(simulation, dt, steering, targetSpeedFraction, input.boost, input.brake);
        } else {
            drive(simulation, playerAutopilot, dt);
        }
        for (AIController ai : aiControllers)
            drive(simulation, ai, dt);
        resetIfTipped(simulation, playerController, dt);
        for (AIController ai : aiControllers)
            resetIfTipped(simulation, ai.controller, dt);
    }

    /** Port of the demo's AI: steer toward a point on its lane ahead of the car, slowing for sharp turns. */
    private void drive(Simulation simulation, AIController ai, float dt) {
        SimpleCarController controller = ai.controller;
        BodyReference body = simulation.bodies.getBodyReference(controller.car.body);
        RigidPose pose = body.getPose();
        Quaternion.transformUnitX(pose.orientation, carX);
        Quaternion.transformUnitY(pose.orientation, carY);
        Quaternion.transformUnitZ(pose.orientation, carZ);
        float forwardVelocity = carZ.dot(body.getVelocity().linear);
        float lookAhead = 5 + forwardVelocity * 2;
        raceTrack.getClosestPoint(pose.position.x + carZ.x * lookAhead, pose.position.z + carZ.z * lookAhead, ai.laneOffset, trackPoint);
        float steeringAngle;
        if (trackPoint[2] * carZ.x + trackPoint[3] * carZ.z < 0) {
            // Don't drive against traffic!
            steeringAngle = controller.maximumSteeringAngle;
        } else {
            float toPointX = trackPoint[0] - pose.position.x, toPointZ = trackPoint[1] - pose.position.z;
            float horizontalOffset = carX.x * toPointX + carX.z * toPointZ;
            float forwardOffset = carZ.x * toPointX + carZ.z * toPointZ;
            steeringAngle = (float) StrictMath.atan2(horizontalOffset, forwardOffset);
        }
        float speedFraction = 0.25f + Math.min(0.75f, Math.max(0, 0.75f * (Math.abs(steeringAngle) - 0.2f) / -0.4f));
        // Upside down or on its side: stop.
        if (carY.y < 0.4f)
            speedFraction = 0;
        controller.update(simulation, dt, steeringAngle, speedFraction, steeringAngle < 0.05f,
                steeringAngle > Math.PI * 0.2f && forwardVelocity > controller.forwardSpeed * 0.6f);
    }

    @Override
    public boolean usesDrivingKeys() {
        return playerControlActive;
    }

    @Override
    public void toggleControl() {
        playerControlActive = !playerControlActive;
    }

    @Override
    public boolean cameraFollowTarget(Vector3 anchor, Vector3 heading) {
        if (!playerControlActive || simulation == null)
            return false;
        RigidPose pose = simulation.bodies.getBodyReference(playerController.car.body).getPose();
        anchor.set(pose.position).addScaled(Quaternion.transformUnitY(pose.orientation, carUp), 1.3f);
        Quaternion.transformUnitZ(pose.orientation, heading);
        return true;
    }

    private final Vector3 carUp = new Vector3();
}
