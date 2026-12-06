package org.firstinspires.ftc.teamcode.simcore;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

public record LimitSwitches(Optional<DeviceName> lower, Optional<DeviceName> upper) {
    public record Switch(DeviceName name, HardStop at) {
        public boolean pressedAt(HardStop stop) {
            return stop == at;
        }
    }

    public static LimitSwitches none() {
        return new LimitSwitches(Optional.empty(), Optional.empty());
    }

    public List<Switch> each() {
        List<Switch> each = new ArrayList<>();
        lower.ifPresent(name -> each.add(new Switch(name, HardStop.LOWER)));
        upper.ifPresent(name -> each.add(new Switch(name, HardStop.UPPER)));
        return each;
    }
}
