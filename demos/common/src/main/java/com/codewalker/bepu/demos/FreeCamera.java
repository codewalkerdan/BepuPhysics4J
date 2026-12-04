package com.codewalker.bepu.demos;

import com.codewalker.bepu.utilities.Vector3;

/** Minimal fly camera shared by the viewers: yaw/pitch plus position, right handed, Y up, looking down -Z at yaw 0. */
public final class FreeCamera {
    public final Vector3 position = new Vector3();
    /** Radians around +Y. */
    public float yaw;
    /** Radians, positive looks up. */
    public float pitch;
    public float speed = 12;
    public float mouseSensitivity = 0.004f;

    public void lookAt(Vector3 from, Vector3 target) {
        position.set(from);
        Vector3 d = new Vector3().sub(target, from).normalize();
        pitch = (float) StrictMath.asin(Math.max(-1, Math.min(1, d.y)));
        yaw = (float) StrictMath.atan2(-d.x, -d.z);
    }

    public Vector3 forward(Vector3 result) {
        float cp = (float) StrictMath.cos(pitch);
        return result.set(-(float) StrictMath.sin(yaw) * cp, (float) StrictMath.sin(pitch), -(float) StrictMath.cos(yaw) * cp);
    }

    public Vector3 right(Vector3 result) {
        return result.set((float) StrictMath.cos(yaw), 0, -(float) StrictMath.sin(yaw));
    }

    public void rotate(float dx, float dy) {
        yaw -= dx * mouseSensitivity;
        pitch -= dy * mouseSensitivity;
        float limit = (float) Math.PI / 2 - 0.01f;
        pitch = Math.max(-limit, Math.min(limit, pitch));
    }

    /** Moves the camera; inputs are -1..1 along right, up and forward. */
    public void move(float rightAmount, float upAmount, float forwardAmount, float dt, boolean fast) {
        Vector3 f = forward(new Vector3());
        Vector3 r = right(new Vector3());
        float s = speed * dt * (fast ? 4 : 1);
        position.addScaled(f, forwardAmount * s).addScaled(r, rightAmount * s).add(0, upAmount * s, 0);
    }
}
