package org.technodot.ftc.twentysix.roboctrl;

public class FallingEdgeTrigger {

    private boolean previous;

    public FallingEdgeTrigger() {
        this(false);
    }

    public FallingEdgeTrigger(boolean initial) {
        this.previous = initial;
    }

    public boolean update(boolean current) {
        boolean result = previous && !current;
        previous = current;
        return result;
    }
}
