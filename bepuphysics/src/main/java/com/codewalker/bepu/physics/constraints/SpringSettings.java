package com.codewalker.bepu.physics.constraints;

import com.codewalker.bepu.utilities.MathHelper;

/** Spring frequency and damping. Port of BepuPhysics.Constraints.SpringSettings (and SpringSettingsWide.ComputeSpringiness). */
public final class SpringSettings {
    public float angularFrequency;
    public float twiceDampingRatio;

    public SpringSettings() {
    }

    /** @param frequency target number of undamped oscillations per unit of time; @param dampingRatio 1 = critical damping. */
    public SpringSettings(float frequency, float dampingRatio) {
        angularFrequency = frequency * MathHelper.TWO_PI;
        twiceDampingRatio = dampingRatio * 2;
    }

    public float getFrequency() {
        return angularFrequency / MathHelper.TWO_PI;
    }

    public void setFrequency(float value) {
        angularFrequency = value * MathHelper.TWO_PI;
    }

    public float getDampingRatio() {
        return twiceDampingRatio / 2f;
    }

    public void setDampingRatio(float value) {
        twiceDampingRatio = value * 2;
    }

    public SpringSettings set(SpringSettings other) {
        angularFrequency = other.angularFrequency;
        twiceDampingRatio = other.twiceDampingRatio;
        return this;
    }

    public SpringSettings copy() {
        return new SpringSettings().set(this);
    }

    public static boolean validate(SpringSettings s) {
        return s.angularFrequency > 0 && Float.isFinite(s.angularFrequency) && s.twiceDampingRatio >= 0 && Float.isFinite(s.twiceDampingRatio);
    }

    /** Output of {@link #computeSpringiness}. */
    public static final class Springiness {
        public float positionErrorToVelocity;
        public float effectiveMassCFMScale;
        public float softnessImpulseScale;
    }

    /** Port of SpringSettingsWide.ComputeSpringiness. */
    public static void computeSpringiness(float angularFrequency, float twiceDampingRatio, float dt, Springiness result) {
        float angularFrequencyDt = angularFrequency * dt;
        result.positionErrorToVelocity = angularFrequency / (angularFrequencyDt + twiceDampingRatio);
        float extra = 1f / (angularFrequencyDt * (angularFrequencyDt + twiceDampingRatio));
        result.effectiveMassCFMScale = 1f / (1f + extra);
        result.softnessImpulseScale = extra * result.effectiveMassCFMScale;
    }

    @Override
    public String toString() {
        return "SpringSettings(frequency=" + getFrequency() + ", dampingRatio=" + getDampingRatio() + ")";
    }
}
