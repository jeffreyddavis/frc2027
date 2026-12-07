package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path2.GraphController;
import java.lang.classfile.*;
import java.lang.reflect.*;
import java.nio.file.*;
import java.util.*;
import java.util.jar.*;
import org.junit.jupiter.api.Test;

class ForkContractTest {
  @Test
  void pinnedBinaryAndReplacement() throws Exception {
    var dir = Path.of("third_party/pathplanner");
    var jar = dir.resolve("PathplannerLib-java-2027.0.0-alpha-7-commandsv3-2.jar");
    var hash =
        HexFormat.of()
            .formatHex(
                java.security.MessageDigest.getInstance("SHA-256").digest(Files.readAllBytes(jar)));
    assertTrue(
        Files.readString(dir.resolve("README.md"))
            .lines()
            .anyMatch(l -> l.contains(jar.getFileName().toString()) && l.contains(hash)));
    try (var zip = new JarFile(jar.toFile())) {
      for (var type : List.of(GraphController.class, GraphController.Target.class)) {
        String file = type.getName().replace('.', '/') + ".class";
        var original =
            ClassFile.of().parse(zip.getInputStream(zip.getJarEntry(file)).readAllBytes());
        var replacement = ClassFile.of().parse(type.getResourceAsStream("/" + file).readAllBytes());
        for (var method : original.methods())
          if (Modifier.isPublic(method.flags().flagsMask()))
            assertTrue(
                replacement.methods().stream()
                    .anyMatch(
                        m ->
                            m.methodName().equalsString(method.methodName().stringValue())
                                && m.methodType().equalsString(method.methodType().stringValue())
                                && Modifier.isPublic(m.flags().flagsMask())
                                && Modifier.isStatic(m.flags().flagsMask())
                                    == Modifier.isStatic(method.flags().flagsMask())),
                method.toString());
      }
    }
    assertNotNull(GraphController.guard);
    assertNotNull(GraphController.logTarget);
    assertEquals(.02, GraphController.PERIOD_SECONDS);
  }
}
