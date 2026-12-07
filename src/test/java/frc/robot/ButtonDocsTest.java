package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import java.nio.file.*;
import java.util.*;
import org.junit.jupiter.api.Test;

public class ButtonDocsTest {
  private static String table(List<? extends Controls.Row> rows) {
    return "| Control | Name | Action | When |\n|---|---|---|---|\n"
        + String.join("\n", rows.stream().map(Controls.Row::markdown).toList())
        + "\n";
  }

  private static String replace(String text, String key, List<? extends Controls.Row> rows) {
    String start = "<!-- " + key + " -->", end = "<!-- /" + key + " -->";
    int i = text.indexOf(start), j = text.indexOf(end);
    if (i < 0 || j < i) throw new IllegalArgumentException("Missing button table markers " + key);
    return text.substring(0, i) + start + "\n" + table(rows) + text.substring(j);
  }

  static void render(boolean save) throws Exception {
    for (String file : List.of("DRIVER", "DEVELOPER")) {
      var path = Path.of("docs", file + ".md");
      String old = Files.readString(path).replace("\r\n", "\n");
      String next = replace(old, "joystick", DriverControls.BINDINGS);
      if (file.equals("DEVELOPER")) next = replace(next, "xbox", TestControls.BINDINGS);
      if (save) Files.writeString(path, next);
      else assertEquals(next, old, "Regenerate " + file + " with .\\gradlew.bat buttonDocs");
    }
  }

  public static void main(String[] args) throws Exception {
    render(true);
    GuideTest.check(true);
  }

  @Test
  void tablesMatch() throws Exception {
    render(false);
  }
}
