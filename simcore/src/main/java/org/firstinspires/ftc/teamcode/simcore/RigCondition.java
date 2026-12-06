package org.firstinspires.ftc.teamcode.simcore;

public enum RigCondition implements MechanismValue {
    FLATTEST_VOLTS(
            "flattest_v",
            "Flattest battery",
            "V",
            "The lowest voltage a run's battery may start at, and the one the exact rig starts at.",
            Noise.FLATTEST_VOLTS,
            1,
            20),
    FRESHEST_VOLTS(
            "freshest_v",
            "Freshest battery",
            "V",
            "The highest voltage a run's battery may start at.",
            Noise.FRESHEST_VOLTS,
            1,
            20),
    RESISTANCE_OHMS(
            "resistance_ohm",
            "Battery resistance",
            "ohm",
            "How far the battery's voltage sags for each amp the motors draw from it, wiring included.",
            0.1,
            0,
            1),
    DRAIN_VOLTS_PER_SECOND(
            "drain_v_per_s",
            "Drain",
            "V/s",
            "How fast the battery runs down as the run goes on.",
            Noise.DRAIN_VOLTS_PER_SECOND,
            0,
            0.1),
    LOOP_SECONDS(
            "loop_s",
            "Loop period",
            "s",
            "The typical time from one loop of the op mode to the next, and the steady one on the exact rig.",
            0.02,
            0.001,
            0.5),
    LOOP_SPREAD(
            "loop_spread",
            "Loop spread",
            "of the period",
            "How much one loop's period varies about the typical one.",
            Noise.LOOP_SPREAD,
            0,
            1),
    SHORTEST_LOOP_SECONDS(
            "shortest_loop_s",
            "Shortest loop",
            "s",
            "No loop is quicker than this.",
            Noise.LEAST_LOOP_SECONDS,
            0.001,
            0.5),
    HICCUP_CHANCE(
            "hiccup_chance",
            "Hiccup chance",
            "per loop",
            "The chance that a loop is a hiccup, a pause far longer than a loop.",
            Noise.HICCUP_CHANCE,
            0,
            1),
    SHORTEST_HICCUP_SECONDS(
            "shortest_hiccup_s",
            "Shortest hiccup",
            "s",
            "The shortest a hiccup lasts, and the longest an ordinary loop may.",
            Noise.SHORTEST_HICCUP_SECONDS,
            0.001,
            2),
    LONGEST_HICCUP_SECONDS(
            "longest_hiccup_s",
            "Longest hiccup",
            "s",
            "The longest a hiccup lasts.",
            Noise.LONGEST_HICCUP_SECONDS,
            0.001,
            2),
    SPREAD(
            "spread",
            "Mechanism spread",
            "of the value",
            "How far a seed may draw each motorized mechanism's motor torque, motor speed and mass from what the rig"
                    + " says, each its own way: 0.1 is within a tenth.",
            Noise.MOTOR_SPREAD,
            0,
            0.5);

    private final String asked;
    private final String label;
    private final String unit;
    private final String says;
    private final double byDefault;
    private final double least;
    private final double most;

    RigCondition(String asked, String label, String unit, String says, double byDefault, double least, double most) {
        this.asked = asked;
        this.label = label;
        this.unit = unit;
        this.says = says;
        this.byDefault = byDefault;
        this.least = least;
        this.most = most;
    }

    @Override
    public String asked() {
        return asked;
    }

    @Override
    public String label() {
        return label;
    }

    @Override
    public String unit() {
        return unit;
    }

    @Override
    public String says() {
        return says;
    }

    @Override
    public double byDefault() {
        return byDefault;
    }

    @Override
    public double least() {
        return least;
    }

    @Override
    public double most() {
        return most;
    }
}
