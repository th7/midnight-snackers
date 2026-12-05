package org.firstinspires.ftc.teamcode.sim;

import java.io.IOException;
import java.nio.file.DirectoryStream;
import java.nio.file.FileSystems;
import java.nio.file.Files;
import java.nio.file.NoSuchFileException;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.nio.file.attribute.PosixFilePermissions;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;

public final class OnDiskStore implements Store {

    private static boolean posix() {
        return FileSystems.getDefault().supportedFileAttributeViews().contains("posix");
    }

    @Override
    public Optional<byte[]> readIfThere(Path file) {
        try {
            return Optional.of(Files.readAllBytes(file));
        } catch (NoSuchFileException absent) {
            return Optional.empty();
        } catch (IOException e) {
            throw new Failed("could not read " + file + ": " + e.getMessage(), e);
        }
    }

    @Override
    public void writeWhole(Path file, byte[] bytes) {
        Path target = file.toAbsolutePath();
        Path directory = target.getParent();
        try {
            ownerOnlyDirectory(directory);
            Path temp = posix
                    ? Files.createTempFile(
                            directory,
                            "." + target.getFileName(),
                            ".saving",
                            PosixFilePermissions.asFileAttribute(PosixFilePermissions.fromString("rw-------")))
                    : Files.createTempFile(directory, "." + target.getFileName(), ".saving");
            try {
                Files.write(temp, bytes);
                Files.move(temp, target, StandardCopyOption.ATOMIC_MOVE, StandardCopyOption.REPLACE_EXISTING);
            } finally {
                Files.deleteIfExists(temp);
            }
        } catch (IOException e) {
            throw new Failed("could not save " + file + ": " + e.getMessage(), e);
        }
    }

    @Override
    public boolean isFile(Path file) {
        return Files.isRegularFile(file);
    }

    @Override
    public void ownerOnlyDirectory(Path directory) {
        try {
            Files.createDirectories(directory);
            if (posix) {
                Files.setPosixFilePermissions(directory, PosixFilePermissions.fromString("rwx------"));
            }
        } catch (IOException e) {
            throw new Failed("could not make the directory " + directory + ": " + e.getMessage(), e);
        }
    }

    @Override
    public List<String> filesIn(Path directory) {
        if (!Files.isDirectory(directory)) {
            return List.of();
        }
        List<String> names = new ArrayList<>();
        try (DirectoryStream<Path> listed = Files.newDirectoryStream(directory)) {
            for (Path one : listed) {
                if (Files.isRegularFile(one)) {
                    names.add(one.getFileName().toString());
                }
            }
        } catch (IOException e) {
            throw new Failed("could not list " + directory + ": " + e.getMessage(), e);
        }
        Collections.sort(names);
        return names;
    }

    @Override
    public void delete(Path file) {
        try {
            Files.deleteIfExists(file);
        } catch (IOException e) {
            throw new Failed("could not delete " + file + ": " + e.getMessage(), e);
        }
    }

    private static final boolean posix = posix();
}
