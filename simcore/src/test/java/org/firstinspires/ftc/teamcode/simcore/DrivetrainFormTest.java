package org.firstinspires.ftc.teamcode.simcore;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.junit.Test;

public class DrivetrainFormTest {
    private static List<String> keys(List<DrivetrainForm.Text> texts) {
        List<String> keys = new ArrayList<>();
        for (DrivetrainForm.Text text : texts) {
            keys.add(text.key());
        }
        return keys;
    }

    private static DrivetrainForm.Group group(DriveLayout layout, String key) {
        for (DrivetrainForm.Group group : DrivetrainForm.groups(layout)) {
            if (group.key().equals(key)) {
                return group;
            }
        }
        throw new AssertionError("no group " + key);
    }

    private static DrivetrainForm.Text text(List<DrivetrainForm.Text> texts, String key) {
        for (DrivetrainForm.Text text : texts) {
            if (text.key().equals(key)) {
                return text;
            }
        }
        throw new AssertionError("no text " + key);
    }

    @Test
    public void aMecanumAsksItsNameItsMotorAndEachWheelsConfiguredNameAndWayOnPositivePower() {
        assertEquals(
                List.of(
                        "name",
                        "motor",
                        "left_front",
                        "left_front_direction",
                        "right_front",
                        "right_front_direction",
                        "left_back",
                        "left_back_direction",
                        "right_back",
                        "right_back_direction"),
                keys(DrivetrainForm.texts(DriveLayout.MECANUM)));
    }

    @Test
    public void aWheelsWayOnPositivePowerIsChosenFromForwardAndBackward() {
        DrivetrainForm.Text way = text(DrivetrainForm.texts(DriveLayout.MECANUM), "right_back_direction");

        assertEquals("Right back on positive power", way.label());
        assertEquals(
                List.of("drives_forward", "drives_backward"),
                ((DrivetrainForm.Text.Chosen) way)
                        .choices().stream().map(MechanismKind.Direction::asked).toList());
    }

    @Test
    public void aTanksOptionalPartsAreItsSecondMotorsTheImuAndEachDeadWheel() {
        List<List<String>> parts = new ArrayList<>();
        for (DrivetrainForm.Group group : DrivetrainForm.groups(DriveLayout.TANK)) {
            parts.add(group.keys());
        }

        assertEquals(
                List.of(
                        List.of("left_second", "left_second_direction"),
                        List.of("right_second", "right_second_direction"),
                        List.of("imu", "imu_logo", "imu_usb"),
                        List.of("parallel_port", "parallel_direction", "parallel_in_per_tick", "parallel_offset_m"),
                        List.of(
                                "perpendicular_port",
                                "perpendicular_direction",
                                "perpendicular_in_per_tick",
                                "perpendicular_offset_m")),
                parts);
    }

    @Test
    public void aMecanumsOptionalPartsAreTheImuAndEachDeadWheel() {
        List<String> groups = new ArrayList<>();
        for (DrivetrainForm.Group group : DrivetrainForm.groups(DriveLayout.MECANUM)) {
            groups.add(group.key());
        }

        assertEquals(List.of("imu", "parallel", "perpendicular"), groups);
    }

    @Test
    public void aDeadWheelIsReadOnOneOfTheDrivetrainsMotorsTheRightBackOrRightForTheParallelOne() {
        DrivetrainForm.Text.Port mecanum = (DrivetrainForm.Text.Port)
                text(group(DriveLayout.MECANUM, "parallel").texts(), "parallel_port");
        DrivetrainForm.Text.Port tank = (DrivetrainForm.Text.Port)
                text(group(DriveLayout.TANK, "perpendicular").texts(), "perpendicular_port");

        assertEquals(List.of("left_front", "right_front", "left_back", "right_back"), mecanum.motors());
        assertEquals("right_back", mecanum.byDefault());
        assertEquals(List.of("left", "left_second", "right", "right_second"), tank.motors());
        assertEquals("left", tank.byDefault());
    }

    @Test
    public void anImusLogoAndUsbFaceOneOfSixWaysRightAndUpUntilSaidOtherwise() {
        DrivetrainForm.Group imu = group(DriveLayout.MECANUM, "imu");
        DrivetrainForm.Text.Chosen logo = (DrivetrainForm.Text.Chosen) text(imu.texts(), "imu_logo");
        DrivetrainForm.Text.Chosen usb = (DrivetrainForm.Text.Chosen) text(imu.texts(), "imu_usb");

        assertEquals(
                List.of("UP", "DOWN", "FORWARD", "BACKWARD", "LEFT", "RIGHT"),
                logo.choices().stream().map(MechanismKind.Direction::asked).toList());
        assertEquals("RIGHT", logo.byDefault());
        assertEquals("UP", usb.byDefault());
        assertEquals("imu", ((DrivetrainForm.Text.Named) text(imu.texts(), "imu")).byDefault());
    }

    @Test
    public void everyPartFilledInWithWhatItHoldsUntilSaidOtherwiseReadsAsADrivetrain() {
        for (DriveLayout layout : DriveLayout.values()) {
            Rig rig = Valid.value(Rig.of(List.of()).then(empty -> empty.adding(layout.kind())));
            RigFile.Entry built = RigFile.entries(rig).get(0);
            Map<String, String> texts = new LinkedHashMap<>(built.texts());
            Map<String, Double> numbers = new LinkedHashMap<>(built.numbers());
            for (DrivetrainForm.Group group : DrivetrainForm.groups(layout)) {
                for (DrivetrainForm.Text text : group.texts()) {
                    texts.put(text.key(), text.byDefaultIn(texts));
                }
                for (MechanismValue value : group.values()) {
                    numbers.put(value.asked(), value.byDefault());
                }
            }

            Checked<Rig> read = RigFile.read(RigFile.FORMAT, List.of(new RigFile.Entry(texts, numbers)));

            assertTrue(layout + ": " + read, read instanceof Checked.Ok<Rig>);
        }
    }
}
