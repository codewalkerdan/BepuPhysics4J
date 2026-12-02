package com.codewalker.bepu.physics.trees;

/**
 * Per thread traversal stacks for tree queries, so a tree (a mesh's, say) can be queried from several worker threads
 * at once, and a query can be nested in another query's callback on the same thread.
 */
final class TraversalStacks {
    private static final ThreadLocal<TraversalStacks> LOCAL = ThreadLocal.withInitial(TraversalStacks::new);

    private int[][] stacks = new int[4][];
    private int depth;

    static TraversalStacks get() {
        return LOCAL.get();
    }

    /** Takes a stack for a query; return it (possibly grown) with {@link #release}. */
    int[] acquire() {
        if (depth == stacks.length)
            stacks = java.util.Arrays.copyOf(stacks, depth * 2);
        int[] stack = stacks[depth];
        if (stack == null)
            stack = stacks[depth] = new int[64];
        ++depth;
        return stack;
    }

    void release(int[] stack) {
        stacks[--depth] = stack;
    }
}
