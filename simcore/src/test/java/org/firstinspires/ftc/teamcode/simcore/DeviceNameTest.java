package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class DeviceNameTest {
    private static String rejection(Checked<?> checked) {
        return checked.fold(value -> "accepted " + value, rule -> rule);
    }

    @Test
    public void aDeviceIsNamedByAnyTextThatIsNotBlankAndHasNoSpaceAroundIt() {
        assertEquals("arm motor", Valid.value(DeviceName.of("arm motor")).name());
        assertEquals("a device's name is not blank, not ' '", rejection(DeviceName.of(" ")));
        assertEquals("a device's name has no space around it, not 'arm '", rejection(DeviceName.of("arm ")));
    }
}
