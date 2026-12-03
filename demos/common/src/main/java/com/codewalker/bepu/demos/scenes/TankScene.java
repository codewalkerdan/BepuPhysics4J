package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoMeshHelper;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.demos.SubgroupCollisionFilter;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyReference;
import com.codewalker.bepu.physics.BodyVelocity;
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
import com.codewalker.bepu.physics.collidables.ContinuousDetection;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.AngularAxisMotor;
import com.codewalker.bepu.physics.constraints.AngularHinge;
import com.codewalker.bepu.physics.constraints.Hinge;
import com.codewalker.bepu.physics.constraints.LinearAxisServo;
import com.codewalker.bepu.physics.constraints.MotorSettings;
import com.codewalker.bepu.physics.constraints.PointOnLineServo;
import com.codewalker.bepu.physics.constraints.ServoSettings;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.physics.constraints.TwistServo;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Tanks: drive one with WASD (Shift goes faster, Space or B brakes), aim the turret with the camera and fire with the
 * left mouse button, among 100 AI tanks that hunt each other across a hilly terrain with buildings. Five hits destroy a
 * tank, which falls apart. Treads are wheels on suspension servos driven by angular motors; turret and barrel follow
 * the aim through twist servos. C switches between the tank and a free camera. Port of bepu's TankDemo.
 */
public final class TankScene extends DemoScene {
    // ------------------------------------------------------------------------------------------------------------
    // Body properties and narrow phase callbacks (TankCallbacks.cs)
    // ------------------------------------------------------------------------------------------------------------

    static final class BodyProperties {
        SubgroupCollisionFilter filter;
        float friction;
        boolean projectile, tankPart;

        BodyProperties(SubgroupCollisionFilter filter, float friction, boolean projectile, boolean tankPart) {
            this.filter = filter;
            this.friction = friction;
            this.projectile = projectile;
            this.tankPart = tankPart;
        }
    }

    /** A projectile hit something; the tank body handle is -1 unless it hit a living tank's part. */
    record ProjectileImpact(BodyHandle projectileHandle, int impactedTankBodyHandle) {
    }

    private static final class Callbacks implements INarrowPhaseCallbacks {
        final CollidableProperty<BodyProperties> properties = new CollidableProperty<>();
        final List<ProjectileImpact> projectileImpacts = new ArrayList<>();
        private final SpringSettings contactSpring = new SpringSettings(30, 1);

        @Override
        public void initialize(Simulation simulation) {
            properties.initialize(simulation);
        }

        @Override
        public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
            // Pairs are sorted so bodies come before statics, and two statics never collide.
            if (b.mobility() != CollidableMobility.STATIC)
                return SubgroupCollisionFilter.allowCollision(properties.get(a.bodyHandle()).filter, properties.get(b.bodyHandle()).filter);
            return a.mobility() == CollidableMobility.DYNAMIC || b.mobility() == CollidableMobility.DYNAMIC;
        }

        private void tryAddProjectileImpact(BodyHandle projectileHandle, CollidableReference impacted) {
            synchronized (projectileImpacts) {
                // A projectile might hit several things in one step; it should only explode once.
                for (ProjectileImpact impact : projectileImpacts)
                    if (impact.projectileHandle().value() == projectileHandle.value())
                        return;
                int tankBody = -1;
                if (impacted.mobility() != CollidableMobility.STATIC) {
                    // A tank part's filter group is the tank's main body handle.
                    BodyProperties impactedProperties = properties.get(impacted.bodyHandle());
                    tankBody = impactedProperties.tankPart ? impactedProperties.filter.groupId : -1;
                }
                projectileImpacts.add(new ProjectileImpact(projectileHandle, tankBody));
            }
        }

        @Override
        public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
            // Wheels stick more than the rest of the tank; two bodies average their friction.
            BodyProperties propertiesA = properties.get(pair.a().bodyHandle());
            BodyProperties propertiesB = pair.b().mobility() != CollidableMobility.STATIC ? properties.get(pair.b().bodyHandle()) : null;
            float friction = propertiesB == null ? propertiesA.friction : (propertiesA.friction + propertiesB.friction) * 0.5f;
            pairMaterial.set(friction, 2, contactSpring);
            if (propertiesA.projectile || (propertiesB != null && propertiesB.projectile)) {
                for (int i = 0; i < manifold.count(); ++i) {
                    // A small negative threshold catches fast projectiles that speculative contacts stopped just short of the surface.
                    if (manifold.getDepth(i) >= -1e-3f) {
                        if (propertiesA.projectile)
                            tryAddProjectileImpact(pair.a().bodyHandle(), pair.b());
                        if (propertiesB != null && propertiesB.projectile)
                            tryAddProjectileImpact(pair.b().bodyHandle(), pair.a());
                        break;
                    }
                }
            }
            return true;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // Tank description and construction (TankPartDescription.cs, TankDescription.cs, Tank.cs)
    // ------------------------------------------------------------------------------------------------------------

    record TankPartDescription(TypedIndex shape, BodyInertia inertia, RigidPose pose, float friction) {
        static TankPartDescription create(float mass, IConvexShape shape, RigidPose pose, float friction, Simulation simulation) {
            return new TankPartDescription(simulation.shapes.add(shape), shape.computeInertia(mass), pose, friction);
        }
    }

    static final class TankDescription {
        TankPartDescription turret, barrel, body;
        Vector3 barrelAnchor, turretAnchor;
        Quaternion turretBasis;
        ServoSettings turretServo, barrelServo;
        SpringSettings turretSpring, barrelSpring;
        Vector3 barrelLocalProjectileSpawn;
        BodyInertia projectileInertia;
        TypedIndex projectileShape;
        float projectileSpeed;
        TypedIndex wheelShape;
        BodyInertia wheelInertia;
        Quaternion wheelOrientation;
        Vector3 leftTreadOffset, rightTreadOffset;
        int wheelCountPerTread;
        float treadSpacing, suspensionLength;
        SpringSettings suspensionSettings;
        float wheelFriction;
    }

    static final class Tank {
        BodyHandle body, turret, barrel;
        ConstraintHandle turretServo, barrelServo;
        final List<BodyHandle> wheelHandles = new ArrayList<>();
        final List<ConstraintHandle> constraints = new ArrayList<>();
        final List<ConstraintHandle> leftMotors = new ArrayList<>(), rightMotors = new ArrayList<>();
        Quaternion fromBodyLocalToTurretBasisLocal;
        Quaternion bodyLocalOrientation;
        Vector3 barrelLocalProjectileSpawn, barrelLocalDirection;
        float projectileSpeed;
        BodyInertia projectileInertia;
        TypedIndex projectileShape;
        // Cached so the bases don't need recomputing.
        TwistServo barrelServoDescription, turretServoDescription;
        private final AngularAxisMotor motorDescription = new AngularAxisMotor(new Vector3(0, -1, 0), 0, new MotorSettings());

        void setSpeed(Simulation simulation, List<ConstraintHandle> motors, float speed, float maximumForce) {
            // Wheels are cylinders rolling around their local Y axis.
            motorDescription.targetVelocity = speed;
            motorDescription.settings.set(new MotorSettings(maximumForce, 1e-6f));
            for (ConstraintHandle motor : motors)
                simulation.solver.applyDescription(motor, motorDescription);
        }

        /** Decomposes an aim direction into the turret's swivel angle and the barrel's pitch angle. */
        float[] computeTurretAngles(Simulation simulation, Vector3 aimDirection) {
            // aimDirection * inverse(body orientation) * body local orientation * inverse(turret basis)
            Quaternion toTurretBasis = Quaternion.concatenate(Quaternion.conjugate(simulation.bodies.getBodyReference(body).getPose().orientation, new Quaternion()),
                    fromBodyLocalToTurretBasisLocal);
            // -Z in the turret basis is angle 0 for both; +Y is 90 degrees of pitch, +X 90 degrees of swivel.
            Vector3 aim = Quaternion.transform(aimDirection, toTurretBasis, new Vector3());
            float targetSwivelAngle = (float) StrictMath.atan2(aim.x, -aim.z);
            float targetPitchAngle = (float) StrictMath.asin(Math.max(-1f, Math.min(1f, -aim.y)));
            return new float[]{targetSwivelAngle, targetPitchAngle};
        }

        void setAim(Simulation simulation, float targetSwivelAngle, float targetPitchAngle) {
            turretServoDescription.targetAngle = targetSwivelAngle;
            simulation.solver.applyDescription(turretServo, turretServoDescription);
            barrelServoDescription.targetAngle = targetPitchAngle;
            simulation.solver.applyDescription(barrelServo, barrelServoDescription);
        }

        Vector3 computeBarrelDirection(Simulation simulation, Vector3 result) {
            return Quaternion.transform(barrelLocalDirection, simulation.bodies.getBodyReference(barrel).getPose().orientation, result);
        }

        BodyHandle fire(Simulation simulation, CollidableProperty<BodyProperties> bodyProperties) {
            BodyReference barrelBody = simulation.bodies.getBodyReference(barrel);
            RigidPose barrelPose = barrelBody.getPose();
            Vector3 projectileSpawn = RigidPose.transform(barrelLocalProjectileSpawn, barrelPose, new Vector3());
            Vector3 barrelDirection = Quaternion.transform(barrelLocalDirection, barrelPose.orientation, new Vector3());
            BodyVelocity velocity = new BodyVelocity(barrelDirection.copy().scale(projectileSpeed).add(barrelBody.getVelocity().linear));
            // Projectiles are fast, so they use continuous collision detection.
            BodyHandle projectileHandle = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(projectileSpawn), velocity, projectileInertia,
                    new CollidableDescription(projectileShape, 0, 0.1f, ContinuousDetection.continuous(1e-3f, 1e-3f)), new BodyActivityDescription(0.01f)));
            // The projectile can't hit the tank that fired it.
            SubgroupCollisionFilter filter = new SubgroupCollisionFilter(body.value());
            filter.collidableSubgroups = 0;
            filter.subgroupMembership = 0;
            bodyProperties.set(projectileHandle, new BodyProperties(filter, 1, true, false));
            barrelBody.setAwake(true);
            barrelBody.applyLinearImpulse(barrelDirection.copy().scale(-projectileSpeed / projectileInertia.inverseMass));
            return projectileHandle;
        }

        private static Quaternion conjugate(Quaternion q) {
            return Quaternion.conjugate(q, new Quaternion());
        }

        private BodyHandle createWheel(Simulation simulation, CollidableProperty<BodyProperties> properties, RigidPose tankPose, RigidPose bodyLocalPose,
                                       TankDescription description, SubgroupCollisionFilter bodyFilter, Vector3 bodyToWheelSuspension, List<ConstraintHandle> motors) {
            Vector3 suspensionDirection = Quaternion.transformUnitX(description.wheelOrientation, new Vector3());
            RigidPose wheelPose = new RigidPose(RigidPose.transform(bodyToWheelSuspension.copy().addScaled(suspensionDirection, description.suspensionLength), tankPose,
                    new Vector3()), Quaternion.concatenate(description.wheelOrientation, tankPose.orientation));
            BodyHandle wheelHandle = simulation.bodies.add(BodyDescription.createDynamic(wheelPose, description.wheelInertia, new CollidableDescription(description.wheelShape),
                    new BodyActivityDescription(0.01f)));
            wheelHandles.add(wheelHandle);
            // A linear axis servo is the suspension spring pushing the wheel down.
            constraints.add(simulation.solver.add(body, wheelHandle, new LinearAxisServo(bodyToWheelSuspension, new Vector3(), suspensionDirection,
                    description.suspensionLength, description.suspensionSettings, ServoSettings.createDefault())));
            // A point on line servo keeps the wheel on its track, without constraining its rotation.
            constraints.add(simulation.solver.add(body, wheelHandle, new PointOnLineServo(bodyToWheelSuspension, new Vector3(), suspensionDirection,
                    new SpringSettings(30, 1), ServoSettings.createDefault())));
            // The angular part of a hinge; the point on line servo handles the linear degrees of freedom. Cylinders roll around local Y.
            Vector3 wheelRotationAxis = Quaternion.transformUnitY(description.wheelOrientation, new Vector3());
            constraints.add(simulation.solver.add(body, wheelHandle, new AngularHinge(Quaternion.transform(wheelRotationAxis, conjugate(bodyLocalPose.orientation)),
                    new Vector3(0, 1, 0), new SpringSettings(30, 1))));
            // The drive motor (its settings are set on the fly).
            ConstraintHandle motorHandle = simulation.solver.add(wheelHandle, body, new AngularAxisMotor(new Vector3(0, 1, 0), 0, new MotorSettings()));
            motors.add(motorHandle);
            constraints.add(motorHandle);
            BodyProperties wheelProperties = new BodyProperties(new SubgroupCollisionFilter(body.value(), 3), description.wheelFriction, false, true);
            // Wheels don't need to be tested against the body or each other.
            SubgroupCollisionFilter.disableCollision(wheelProperties.filter, bodyFilter);
            SubgroupCollisionFilter.disableCollision(wheelProperties.filter, wheelProperties.filter);
            properties.set(wheelHandle, wheelProperties);
            return wheelHandle;
        }

        private static BodyHandle createPart(Simulation simulation, TankPartDescription part, RigidPose pose, CollidableProperty<BodyProperties> properties) {
            RigidPose bodyPose = RigidPose.multiply(part.pose(), pose, new RigidPose());
            BodyHandle handle = simulation.bodies.add(BodyDescription.createDynamic(bodyPose, part.inertia(), new CollidableDescription(part.shape()),
                    new BodyActivityDescription(0.01f)));
            properties.set(handle, new BodyProperties(null, part.friction(), false, true));
            return handle;
        }

        static Tank create(Simulation simulation, CollidableProperty<BodyProperties> properties, RigidPose pose, TankDescription description) {
            Tank tank = new Tank();
            tank.body = createPart(simulation, description.body, pose, properties);
            tank.turret = createPart(simulation, description.turret, pose, properties);
            tank.barrel = createPart(simulation, description.barrel, pose, properties);
            // The tank's body handle is the group id of all its parts' filters.
            SubgroupCollisionFilter bodyFilter = properties.get(tank.body).filter = new SubgroupCollisionFilter(tank.body.value(), 0);
            SubgroupCollisionFilter turretFilter = properties.get(tank.turret).filter = new SubgroupCollisionFilter(tank.body.value(), 1);
            SubgroupCollisionFilter barrelFilter = properties.get(tank.barrel).filter = new SubgroupCollisionFilter(tank.body.value(), 2);
            SubgroupCollisionFilter.disableCollision(bodyFilter, turretFilter);
            SubgroupCollisionFilter.disableCollision(turretFilter, barrelFilter);
            Matrix3x3 turretBasis = Matrix3x3.createFromQuaternion(description.turretBasis);
            RigidPose bodyPose = description.body.pose(), turretPose = description.turret.pose(), barrelPose = description.barrel.pose();

            // Attach the turret to the body.
            tank.constraints.add(simulation.solver.add(tank.body, tank.turret, new Hinge(RigidPose.transformByInverse(description.turretAnchor, bodyPose, new Vector3()),
                    Quaternion.transform(turretBasis.y, conjugate(bodyPose.orientation)), RigidPose.transformByInverse(description.turretAnchor, turretPose, new Vector3()),
                    Quaternion.transform(turretBasis.y, conjugate(turretPose.orientation)), new SpringSettings(30, 1))));
            // A twist servo controls the one angular degree of freedom; it needs a measurement basis to interpret the target angle.
            Matrix3x3 turretSwivelBasis = new Matrix3x3();
            turretSwivelBasis.z.set(turretBasis.y).negate();
            turretSwivelBasis.x.set(turretBasis.z).negate();
            turretSwivelBasis.y.set(turretBasis.x);
            Quaternion turretSwivelBasisQuaternion = Quaternion.createFromRotationMatrix(turretSwivelBasis, new Quaternion());
            tank.turretServoDescription = new TwistServo(Quaternion.concatenate(turretSwivelBasisQuaternion, conjugate(bodyPose.orientation)),
                    Quaternion.concatenate(turretSwivelBasisQuaternion, conjugate(turretPose.orientation)), 0, description.turretSpring, description.turretServo);
            tank.turretServo = simulation.solver.add(tank.body, tank.turret, tank.turretServoDescription);
            tank.constraints.add(tank.turretServo);

            // Attach the barrel to the turret.
            tank.constraints.add(simulation.solver.add(tank.turret, tank.barrel, new Hinge(RigidPose.transformByInverse(description.barrelAnchor, turretPose, new Vector3()),
                    Quaternion.transform(turretBasis.x, conjugate(turretPose.orientation)), RigidPose.transformByInverse(description.barrelAnchor, barrelPose, new Vector3()),
                    Quaternion.transform(turretBasis.x, conjugate(barrelPose.orientation)), new SpringSettings(30, 1))));
            Matrix3x3 barrelPitchBasis = new Matrix3x3();
            barrelPitchBasis.z.set(turretBasis.x).negate();
            barrelPitchBasis.x.set(turretBasis.z).negate();
            barrelPitchBasis.y.set(turretBasis.y).negate();
            Quaternion barrelPitchBasisQuaternion = Quaternion.createFromRotationMatrix(barrelPitchBasis, new Quaternion());
            tank.barrelServoDescription = new TwistServo(Quaternion.concatenate(barrelPitchBasisQuaternion, conjugate(turretPose.orientation)),
                    Quaternion.concatenate(barrelPitchBasisQuaternion, conjugate(barrelPose.orientation)), 0, description.barrelSpring, description.barrelServo);
            tank.barrelServo = simulation.solver.add(tank.turret, tank.barrel, tank.barrelServoDescription);
            tank.constraints.add(tank.barrelServo);

            Vector3 treadDirection = Quaternion.transformUnitZ(description.wheelOrientation, new Vector3());
            float treadStart = description.treadSpacing * (description.wheelCountPerTread - 1) * -0.5f;
            BodyHandle previousLeftWheel = null, previousRightWheel = null;
            for (int i = 0; i < description.wheelCountPerTread; ++i) {
                Vector3 wheelOffsetFromTread = treadDirection.copy().scale(treadStart + i * description.treadSpacing);
                BodyHandle rightWheel = tank.createWheel(simulation, properties, pose, bodyPose, description, bodyFilter,
                        description.rightTreadOffset.copy().add(wheelOffsetFromTread).sub(bodyPose.position), tank.rightMotors);
                BodyHandle leftWheel = tank.createWheel(simulation, properties, pose, bodyPose, description, bodyFilter,
                        description.leftTreadOffset.copy().add(wheelOffsetFromTread).sub(bodyPose.position), tank.leftMotors);
                if (i >= 1) {
                    // Wheels in a tread are linked by motors targeting zero relative velocity, to share the drive forces.
                    AngularAxisMotor link = new AngularAxisMotor(new Vector3(0, 1, 0), 0, new MotorSettings(Float.MAX_VALUE, 1e-4f));
                    tank.constraints.add(simulation.solver.add(previousLeftWheel, leftWheel, link));
                    tank.constraints.add(simulation.solver.add(previousRightWheel, rightWheel, link));
                }
                previousLeftWheel = leftWheel;
                previousRightWheel = rightWheel;
            }
            // Aim directions go to the turret basis through: inverse(body orientation) * body local orientation * inverse(turret basis).
            tank.fromBodyLocalToTurretBasisLocal = Quaternion.concatenate(bodyPose.orientation, conjugate(description.turretBasis));
            tank.bodyLocalOrientation = bodyPose.orientation.copy();
            tank.barrelLocalProjectileSpawn = description.barrelLocalProjectileSpawn;
            tank.barrelLocalDirection = Quaternion.transform(turretBasis.z.copy().negate(), conjugate(barrelPose.orientation), new Vector3());
            tank.projectileInertia = description.projectileInertia;
            tank.projectileShape = description.projectileShape;
            tank.projectileSpeed = description.projectileSpeed;
            return tank;
        }

        private static void clearBodyProperties(BodyProperties properties) {
            // Pieces of a destroyed tank collide with each other and no longer count as a living tank.
            properties.filter = new SubgroupCollisionFilter(properties.filter.groupId);
            properties.tankPart = false;
        }

        /** Removes every binding constraint and lets the tank fall apart. */
        void explode(Simulation simulation, CollidableProperty<BodyProperties> properties) {
            for (BodyHandle wheel : wheelHandles)
                clearBodyProperties(properties.get(wheel));
            clearBodyProperties(properties.get(body));
            clearBodyProperties(properties.get(turret));
            clearBodyProperties(properties.get(barrel));
            BodyReference turretBody = simulation.bodies.getBodyReference(turret);
            turretBody.setAwake(true);
            turretBody.getVelocity().linear.add(0, 10, 0);
            for (ConstraintHandle constraint : constraints)
                simulation.solver.remove(constraint);
            constraints.clear();
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // Control (TankController.cs, AITank.cs)
    // ------------------------------------------------------------------------------------------------------------

    static final class TankController {
        final Tank tank;
        final float speed, force, zoomMultiplier, idleForce, brakeForce;
        private float previousLeftTargetSpeed, previousLeftForce, previousRightTargetSpeed, previousRightForce, previousTurretSwivel, previousBarrelPitch;

        TankController(Tank tank, float speed, float force, float zoomMultiplier, float idleForce, float brakeForce) {
            this.tank = tank;
            this.speed = speed;
            this.force = force;
            this.zoomMultiplier = zoomMultiplier;
            this.idleForce = idleForce;
            this.brakeForce = brakeForce;
        }

        void updateMovementAndAim(Simulation simulation, float leftTargetSpeedFraction, float rightTargetSpeedFraction, boolean zoom, boolean brakeLeft,
                                  boolean brakeRight, Vector3 aimDirection) {
            float leftTargetSpeed = brakeLeft ? 0 : leftTargetSpeedFraction * speed;
            float rightTargetSpeed = brakeRight ? 0 : rightTargetSpeedFraction * speed;
            if (zoom) {
                leftTargetSpeed *= zoomMultiplier;
                rightTargetSpeed *= zoomMultiplier;
            }
            float leftForce = brakeLeft ? brakeForce : leftTargetSpeedFraction == 0 ? idleForce : force;
            float rightForce = brakeRight ? brakeForce : rightTargetSpeedFraction == 0 ? idleForce : force;
            float[] angles = tank.computeTurretAngles(simulation, aimDirection);
            // Applying descriptions wakes the tank, so only do it when something changed.
            if (leftTargetSpeed != previousLeftTargetSpeed || rightTargetSpeed != previousRightTargetSpeed || leftForce != previousLeftForce
                    || rightForce != previousRightForce || angles[0] != previousTurretSwivel || angles[1] != previousBarrelPitch) {
                tank.setSpeed(simulation, tank.leftMotors, leftTargetSpeed, leftForce);
                tank.setSpeed(simulation, tank.rightMotors, rightTargetSpeed, rightForce);
                previousLeftTargetSpeed = leftTargetSpeed;
                previousRightTargetSpeed = rightTargetSpeed;
                previousLeftForce = leftForce;
                previousRightForce = rightForce;
                tank.setAim(simulation, angles[0], angles[1]);
                previousTurretSwivel = angles[0];
                previousBarrelPitch = angles[1];
            }
        }
    }

    static final class AITank {
        final TankController controller;
        int target;
        float movementTargetX, movementTargetZ;
        long lastShotFrame;
        int hitPoints = 5;

        AITank(TankController controller) {
            this.controller = controller;
        }

        void update(TankScene scene, Simulation simulation, int aiIndex) {
            Tank tank = controller.tank;
            RigidPose currentPose = simulation.bodies.getBodyReference(tank.body).getPose();
            Vector3 tankUp = Quaternion.transformUnitY(Quaternion.concatenate(Quaternion.conjugate(tank.bodyLocalOrientation, new Quaternion()), currentPose.orientation),
                    new Vector3());
            if (tankUp.y < -0.5f) {
                // Flipped over; nothing to do but sit there.
                controller.updateMovementAndAim(simulation, 0, 0, false, false, false, new Vector3(1, 0, 0));
                return;
            }
            List<AITank> aiTanks = scene.aiTanks;
            Random random = scene.random;
            if (target >= aiTanks.size() || target == aiIndex || random.nextDouble() < 1f / 250f) {
                if (aiTanks.size() > 1) {
                    do {
                        target = random.nextInt(aiTanks.size());
                    } while (target == aiIndex);
                }
            }
            AITank targetTank = aiTanks.get(target);
            Vector3 targetTankPosition = simulation.bodies.getBodyReference(targetTank.controller.tank.body).getPose().position;
            if (random.nextDouble() < 1f / 250f) {
                // Pick a spot near the target to drive to.
                float offsetX, offsetZ, offsetLengthSquared;
                do {
                    offsetX = (float) (random.nextDouble() - 0.5) * 150;
                    offsetZ = (float) (random.nextDouble() - 0.5) * 150;
                    offsetLengthSquared = offsetX * offsetX + offsetZ * offsetZ;
                } while (offsetLengthSquared > 150 * 150 || offsetLengthSquared < 50 * 50);
                movementTargetX = Math.min(scene.playAreaMaxX, Math.max(scene.playAreaMinX, targetTankPosition.x + offsetX));
                movementTargetZ = Math.min(scene.playAreaMaxZ, Math.max(scene.playAreaMinZ, targetTankPosition.z + offsetZ));
            }
            Vector3 offset = new Vector3(movementTargetX - currentPose.position.x, 0, movementTargetZ - currentPose.position.z);
            Vector3 localMovementOffset = Quaternion.transform(offset,
                    Quaternion.concatenate(Quaternion.conjugate(currentPose.orientation, new Quaternion()), tank.bodyLocalOrientation), new Vector3());
            float directionX = localMovementOffset.x, directionY = -localMovementOffset.z;
            float targetDirectionLength = (float) Math.sqrt(directionX * directionX + directionY * directionY);
            if (targetDirectionLength > 1e-10f) {
                directionX /= targetDirectionLength;
                directionY /= targetDirectionLength;
            } else {
                directionX = 0;
                directionY = 1;
            }
            float turnWeight = directionY > 0 ? directionX : directionX > 0 ? 1f : -1f;
            float speedMultiplier = Math.min(targetDirectionLength * 0.05f, 1f);
            float leftTrack = Math.min(1f, 2f * turnWeight + 1f) * speedMultiplier;
            float rightTrack = Math.min(1f, -2f * turnWeight + 1f) * speedMultiplier;
            boolean zoom = targetDirectionLength > 50 && directionY > 0.8f;
            Vector3 barrelToTarget = new Vector3().sub(targetTankPosition, simulation.bodies.getBodyReference(tank.barrel).getPose().position);
            float barrelToTargetLength = barrelToTarget.length();
            if (barrelToTargetLength > 1e-10f)
                barrelToTarget.scale(1 / barrelToTargetLength);
            else
                barrelToTarget.set(0, 1, 0);
            controller.updateMovementAndAim(simulation, leftTrack, rightTrack, zoom, false, false, barrelToTarget);
            if (scene.frameIndex > lastShotFrame + 60) {
                if (barrelToTargetLength > 1e-10f && barrelToTargetLength < 100) {
                    Vector3 barrelDirection = tank.computeBarrelDirection(simulation, new Vector3());
                    if (barrelDirection.dot(barrelToTarget) > 0.98f)
                        tank.fire(simulation, scene.callbacks.properties);
                }
                lastShotFrame = scene.frameIndex;
            }
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    // The scene (TankDemo.cs)
    // ------------------------------------------------------------------------------------------------------------

    private static final class Explosion {
        final Vector3 position;
        final float scale;
        final int color;
        int age;

        Explosion(Vector3 position, float scale, int color) {
            this.position = position;
            this.scale = scale;
            this.color = color;
        }
    }

    private static final int AI_TANK_COUNT = 100, EXPLOSION_FRAMES = 6;
    private final Callbacks callbacks = new Callbacks();
    private TankController playerController;
    final List<AITank> aiTanks = new ArrayList<>();
    final Random random = new Random(5);
    float playAreaMinX, playAreaMinZ, playAreaMaxX, playAreaMaxZ;
    long frameIndex;
    private long lastPlayerShotFrameIndex = -1000;
    private boolean playerControlActive = true;
    private final List<Explosion> explosions = new ArrayList<>();
    /** Explosion spheres by scale (1 or 3) and age, so the viewers can reuse their meshes. */
    private final Sphere[][] explosionShapes = new Sphere[2][EXPLOSION_FRAMES];
    private final RigidPose explosionPose = new RigidPose();
    private Simulation simulation;

    @Override
    public String name() {
        return "Tanks";
    }

    @Override
    public String controlsText() {
        String remaining = aiTanks.isEmpty() ? "ya did it!" : aiTanks.size() + " enemy tanks remaining";
        return playerControlActive ? remaining + " | WASD drive, Shift faster, Space/B brake, mouse aims, left click fires, C free camera"
                : remaining + " | C drive the tank";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 5, 10);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 5, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(callbacks, new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(6, 1));
    }

    private static float getHeightForPosition(float x, float y, int planeWidth, float inverseTerrainScale, float terrainPositionX, float terrainPositionY) {
        float normalizedX = (x - terrainPositionX) * inverseTerrainScale;
        float normalizedY = (y - terrainPositionY) * inverseTerrainScale;
        float octave0 = (float) ((StrictMath.sin((normalizedX + 5f) * 0.05f) + StrictMath.sin((normalizedY + 11) * 0.05f)) * 3.8f);
        float octave1 = (float) ((StrictMath.sin((normalizedX + 17) * 0.15f) + StrictMath.sin((normalizedY + 47) * 0.15f)) * 1.5f);
        float octave2 = (float) ((StrictMath.sin((normalizedX + 37) * 0.35f) + StrictMath.sin((normalizedY + 93) * 0.35f)) * 0.5f);
        float octave3 = (float) ((StrictMath.sin((normalizedX + 53) * 0.65f) + StrictMath.sin((normalizedY + 131) * 0.65f)) * 0.3f);
        float octave4 = (float) ((StrictMath.sin((normalizedX + 67) * 1.50f) + StrictMath.sin((normalizedY + 13) * 1.5f)) * 0.1525f);
        float distanceToEdge = planeWidth / 2 - Math.max(Math.abs(normalizedX - planeWidth / 2), Math.abs(normalizedY - planeWidth / 2));
        // Flatten a circle in the middle so the player starts on level ground.
        float offsetX = planeWidth * 0.5f - normalizedX, offsetY = planeWidth * 0.5f - normalizedY;
        float distanceToCenterSquared = offsetX * offsetX + offsetY * offsetY;
        float centerCircleSize = 30f, fadeoutBoundary = 50f;
        float outsideWeight = Math.min(1f, Math.max(0, distanceToCenterSquared - centerCircleSize * centerCircleSize)
                / (fadeoutBoundary * fadeoutBoundary - centerCircleSize * centerCircleSize));
        float edgeRamp = 25f / (5 * distanceToEdge + 1);
        return outsideWeight * (octave0 + octave1 + octave2 + octave3 + octave4 + edgeRamp);
    }

    @Override
    public void initialize(Simulation simulation) {
        this.simulation = simulation;
        for (int s = 0; s < 2; ++s)
            for (int age = 0; age < EXPLOSION_FRAMES; ++age)
                explosionShapes[s][age] = new Sphere((s == 0 ? 1 : 3) * (0.25f + (float) Math.sqrt(age)));
        Cylinder wheelShape = new Cylinder(0.4f, 0.18f);
        Sphere projectileShape = new Sphere(0.1f);
        TankDescription tankDescription = new TankDescription();
        tankDescription.body = TankPartDescription.create(10, new Box(4, 1, 5), new RigidPose(), 0.5f, simulation);
        tankDescription.turret = TankPartDescription.create(1, new Box(1.5f, 0.7f, 2), new RigidPose(new Vector3(0, 0.85f, 0.4f)), 0.5f, simulation);
        tankDescription.barrel = TankPartDescription.create(0.5f, new Box(0.2f, 0.2f, 3), new RigidPose(new Vector3(0, 0.85f, 0.4f - 1f - 1.5f)), 0.5f, simulation);
        tankDescription.turretAnchor = new Vector3(0, 0.5f, 0.4f);
        tankDescription.barrelAnchor = new Vector3(0, 0.5f + 0.35f, 0.4f - 1f);
        tankDescription.turretBasis = Quaternion.identity();
        tankDescription.turretServo = new ServoSettings(1, 0, 40);
        tankDescription.turretSpring = new SpringSettings(10, 1);
        tankDescription.barrelServo = new ServoSettings(1, 0, 40);
        tankDescription.barrelSpring = new SpringSettings(10, 1);
        tankDescription.projectileShape = simulation.shapes.add(projectileShape);
        tankDescription.projectileSpeed = 100;
        tankDescription.barrelLocalProjectileSpawn = new Vector3(0, 0, -1.5f);
        tankDescription.projectileInertia = projectileShape.computeInertia(0.2f);
        tankDescription.leftTreadOffset = new Vector3(-1.9f, 0, 0);
        tankDescription.rightTreadOffset = new Vector3(1.9f, 0, 0);
        tankDescription.suspensionLength = 1;
        tankDescription.suspensionSettings = new SpringSettings(2.5f, 1.5f);
        tankDescription.wheelShape = simulation.shapes.add(wheelShape);
        tankDescription.wheelInertia = wheelShape.computeInertia(0.25f);
        tankDescription.wheelFriction = 1;
        tankDescription.treadSpacing = 1;
        tankDescription.wheelCountPerTread = 5;
        tankDescription.wheelOrientation = Quaternion.createFromAxisAngle(Vector3.unitZ(), (float) Math.PI * -0.5f);

        playerController = new TankController(Tank.create(simulation, callbacks.properties, new RigidPose(new Vector3(0, 10, 0)), tankDescription), 20, 5, 2, 1, 3.5f);

        int planeWidth = 257;
        float terrainScale = 3, inverseTerrainScale = 1f / terrainScale;
        float terrainPositionX = (1 - planeWidth) * terrainScale * 0.5f, terrainPositionY = terrainPositionX;
        float landmarkMin = planeWidth * terrainScale * -0.45f, landmarkMax = planeWidth * terrainScale * 0.45f, landmarkSpan = landmarkMax - landmarkMin;
        for (int j = 0; j < 25; ++j) {
            Box buildingShape = new Box(10 + random.nextFloat() * 10, 20 + random.nextFloat() * 20, 10 + random.nextFloat() * 10);
            Vector3 position = new Vector3(landmarkMin + landmarkSpan * random.nextFloat(), 0 * random.nextFloat(), landmarkMin + landmarkSpan * random.nextFloat());
            position.y = buildingShape.halfHeight - 4f + getHeightForPosition(position.x, position.z, planeWidth, inverseTerrainScale, terrainPositionX, terrainPositionY);
            simulation.statics.add(new StaticDescription(position, Quaternion.createFromAxisAngle(Vector3.unitY(), random.nextFloat() * (float) Math.PI),
                    simulation.shapes.add(buildingShape)));
        }
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(DemoMeshHelper.createDeformedPlane(planeWidth, planeWidth, (vX, vY) -> {
            float x = vX * terrainScale + terrainPositionX, z = vY * terrainScale + terrainPositionY;
            return new Vector3(x, getHeightForPosition(x, z, planeWidth, inverseTerrainScale, terrainPositionX, terrainPositionY), z);
        }, new Vector3(1, 1, 1)))));

        playAreaMinX = playAreaMinZ = landmarkMin;
        playAreaMaxX = playAreaMaxZ = landmarkMax;
        for (int i = 0; i < AI_TANK_COUNT; ++i) {
            float x = landmarkMin + random.nextFloat() * landmarkSpan, z = landmarkMin + random.nextFloat() * landmarkSpan;
            RigidPose pose = new RigidPose(new Vector3(x, 10, z), Quaternion.createFromAxisAngle(Vector3.unitY(), random.nextFloat() * 0.1f));
            aiTanks.add(new AITank(new TankController(Tank.create(simulation, callbacks.properties, pose, tankDescription), 20, 5, 2, 1, 3.5f)));
        }
    }

    /** Runs before each timestep: drives the tanks, then resolves the impacts the previous step found. */
    @Override
    public void update(Simulation simulation, float dt) {
        if (playerControlActive) {
            float leftFraction = 0, rightFraction = 0;
            boolean left = input.left, right = input.right;
            if (input.forward) {
                leftFraction = left == right ? 1 : left ? 0.5f : 1;
                rightFraction = left == right ? 1 : left ? 1 : 0.5f;
            } else if (input.backward) {
                leftFraction = left == right ? -1 : left ? -0.5f : -1;
                rightFraction = left == right ? -1 : left ? -1 : -0.5f;
            } else if (left != right) {
                leftFraction = left ? -1 : 1;
                rightFraction = left ? 1 : -1;
            }
            boolean brake = input.brake || input.jump;
            playerController.updateMovementAndAim(simulation, leftFraction, rightFraction, input.boost, brake, brake, camera.forward(new Vector3()));
        }
        for (int i = 0; i < aiTanks.size(); ++i)
            aiTanks.get(i).update(this, simulation, i);
        ++frameIndex;

        for (ProjectileImpact impact : callbacks.projectileImpacts) {
            if (!simulation.bodies.bodyExists(impact.projectileHandle()))
                continue;
            explosions.add(new Explosion(simulation.bodies.getBodyReference(impact.projectileHandle()).getPose().position.copy(), 1, 0xFF8000));
            simulation.bodies.remove(impact.projectileHandle());
            if (impact.impactedTankBodyHandle() >= 0) {
                for (int aiIndex = 0; aiIndex < aiTanks.size(); ++aiIndex) {
                    AITank aiTank = aiTanks.get(aiIndex);
                    if (aiTank.controller.tank.body.value() == impact.impactedTankBodyHandle()) {
                        if (--aiTank.hitPoints == 0) {
                            explosions.add(new Explosion(simulation.bodies.getBodyReference(aiTank.controller.tank.turret).getPose().position.copy(), 3, 0xFF0000));
                            aiTank.controller.tank.explode(simulation, callbacks.properties);
                            aiTanks.set(aiIndex, aiTanks.get(aiTanks.size() - 1));
                            aiTanks.remove(aiTanks.size() - 1);
                        }
                        break;
                    }
                }
            }
        }
        callbacks.projectileImpacts.clear();
        for (int i = explosions.size() - 1; i >= 0; --i) {
            if (++explosions.get(i).age >= EXPLOSION_FRAMES) {
                explosions.set(i, explosions.get(explosions.size() - 1));
                explosions.remove(explosions.size() - 1);
            }
        }
    }

    @Override
    public boolean shoot(Simulation simulation, Vector3 origin, Vector3 direction) {
        if (!playerControlActive)
            return false;
        if (frameIndex > lastPlayerShotFrameIndex + 60) {
            playerController.tank.fire(simulation, callbacks.properties);
            lastPlayerShotFrameIndex = frameIndex;
        }
        return true;
    }

    @Override
    public void drawShapes(Simulation simulation, ShapeSink shapes) {
        for (Explosion explosion : explosions) {
            explosionPose.position.set(explosion.position);
            shapes.shape(explosionShapes[explosion.scale == 1 ? 0 : 1][explosion.age], explosionPose, explosion.color);
        }
    }

    @Override
    public boolean usesDrivingKeys() {
        return playerControlActive;
    }

    @Override
    public void toggleControl() {
        playerControlActive = !playerControlActive;
    }

    /** Bepu's tank camera: above and slightly behind the tank, with the mouse free to aim (the heading is left zero). */
    @Override
    public boolean cameraFollowTarget(Vector3 anchor, Vector3 heading) {
        if (!playerControlActive || simulation == null)
            return false;
        RigidPose pose = simulation.bodies.getBodyReference(playerController.tank.body).getPose();
        anchor.set(pose.position).addScaled(Quaternion.transformUnitY(pose.orientation, new Vector3()), 3)
                .addScaled(Quaternion.transformUnitZ(pose.orientation, new Vector3()), 0.4f);
        heading.set(0, 0, 0);
        return true;
    }
}
