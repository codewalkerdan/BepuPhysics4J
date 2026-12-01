package com.codewalker.bepu.demos;

/**
 * Bit masks which control whether different members of a group of objects can collide with each other. Port of the
 * bepu demos' {@code SubgroupCollisionFilter} (RagdollDemo.cs). Mutable, so it can be adjusted in place after being
 * stored in a {@link com.codewalker.bepu.physics.CollidableProperty}.
 */
public final class SubgroupCollisionFilter {
    private static final int ALL = 0xFFFF;

    /** A mask of 16 bits, each set bit representing a subgroup that this object belongs to. */
    public int subgroupMembership;
    /** A mask of 16 bits, each set bit representing a subgroup that this object can interact with. */
    public int collidableSubgroups;
    /** Id of the owner of the object. Objects belonging to different groups always collide. */
    public int groupId;

    /** Creates a filter that collides with everything in the group. */
    public SubgroupCollisionFilter(int groupId) {
        this.groupId = groupId;
        subgroupMembership = ALL;
        collidableSubgroups = ALL;
    }

    /** Creates a filter that belongs to one subgroup (0 to 15) and can collide with any other subgroup. */
    public SubgroupCollisionFilter(int groupId, int subgroupId) {
        checkSubgroup(subgroupId);
        this.groupId = groupId;
        subgroupMembership = 1 << subgroupId;
        collidableSubgroups = ALL;
    }

    /** Toggles collision between this filter and the given subgroup (bepu's XOR; call once to disable). */
    public void disableCollision(int subgroupId) {
        checkSubgroup(subgroupId);
        collidableSubgroups ^= 1 << subgroupId;
    }

    /** Removes collisions between {@code a} and the subgroups of {@code b}, and vice versa. */
    public static void disableCollision(SubgroupCollisionFilter a, SubgroupCollisionFilter b) {
        a.collidableSubgroups &= ~b.subgroupMembership & ALL;
        b.collidableSubgroups &= ~a.subgroupMembership & ALL;
    }

    /** True if the filters can collide: different groups, or b's membership is among a's collidable subgroups. */
    public static boolean allowCollision(SubgroupCollisionFilter a, SubgroupCollisionFilter b) {
        return a.groupId != b.groupId || (a.collidableSubgroups & b.subgroupMembership) != 0;
    }

    private static void checkSubgroup(int subgroupId) {
        if (subgroupId < 0 || subgroupId >= 16)
            throw new IllegalArgumentException("The subgroup masks hold 16 bits; subgroup ids must be 0 to 15, got " + subgroupId);
    }
}
