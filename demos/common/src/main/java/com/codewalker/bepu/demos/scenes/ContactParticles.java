package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Vector3;

import java.util.ArrayList;
import java.util.List;

/**
 * Green particles that puff up from new contacts and drift along their normals, as in bepu's contact event and collision
 * tracking demos. {@link #add} is thread safe; particles join on the next {@link #update}.
 */
final class ContactParticles {
    private static final int MAXIMUM_PARTICLES = 128, RADIUS_LEVELS = 32;
    private static final float MAXIMUM_AGE = 0.7325f;

    private static final class Particle {
        final Vector3 position = new Vector3(), normal = new Vector3();
        float age;
    }

    private final List<Particle> particles = new ArrayList<>();
    private final List<Particle> newParticles = new ArrayList<>();
    /** Spheres of increasing radius, so the viewers can reuse the meshes of growing and shrinking particles. */
    private final Sphere[] shapes = new Sphere[RADIUS_LEVELS];
    private final RigidPose pose = new RigidPose();

    ContactParticles() {
        float maximumRadius = 0;
        for (int i = 0; i <= 100; ++i)
            maximumRadius = Math.max(maximumRadius, radius(MAXIMUM_AGE * i / 100));
        for (int i = 0; i < RADIUS_LEVELS; ++i)
            shapes[i] = new Sphere(maximumRadius * (i + 1) / RADIUS_LEVELS);
    }

    private static float radius(float age) {
        return age * (age * (0.135f - 2.7f * age) + 1.35f);
    }

    /** Adds a particle at a contact, whose offset is relative to the position of collidable A of its pair. */
    void add(Simulation simulation, Vector3 contactOffset, Vector3 contactNormal, CollidableReference firstCollidableInPair) {
        Vector3 positionA = firstCollidableInPair.mobility() == CollidableMobility.STATIC ? simulation.statics.getPose(firstCollidableInPair.staticHandle()).position
                : simulation.bodies.getBodyReference(firstCollidableInPair.bodyHandle()).getPose().position;
        Particle particle = new Particle();
        particle.position.add(contactOffset, positionA);
        particle.normal.set(contactNormal);
        synchronized (newParticles) {
            newParticles.add(particle);
        }
    }

    void update(float dt) {
        for (int i = particles.size() - 1; i >= 0; --i) {
            Particle particle = particles.get(i);
            particle.age += dt;
            if (particle.age > MAXIMUM_AGE) {
                particles.set(i, particles.get(particles.size() - 1));
                particles.remove(particles.size() - 1);
            } else {
                particle.position.addScaled(particle.normal, 2 * dt);
            }
        }
        synchronized (newParticles) {
            for (Particle particle : newParticles)
                if (particles.size() < MAXIMUM_PARTICLES)
                    particles.add(particle);
            newParticles.clear();
        }
    }

    void draw(DemoScene.ShapeSink sink) {
        float maximumRadius = shapes[RADIUS_LEVELS - 1].radius;
        for (Particle particle : particles) {
            int level = Math.max(0, Math.min(RADIUS_LEVELS - 1, Math.round(radius(particle.age) / maximumRadius * RADIUS_LEVELS) - 1));
            pose.position.set(particle.position);
            sink.shape(shapes[level], pose, 0x00FF00);
        }
    }
}
