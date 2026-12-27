package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import com.sun.source.tree.*;
import com.sun.source.util.*;
import java.nio.file.*;
import java.util.*;
import java.util.regex.*;
import javax.tools.*;
import org.junit.jupiter.api.Test;

/** Guide references are ordinary relative links. Edit targets also name a declaration or key. */
class GuideTest {
  private static final Pattern LINK = Pattern.compile("\\[([^\\]]+)]\\(([^)]+)\\)");
  private static final Pattern LINE = Pattern.compile("(.+), line (\\d+)");
  private static final Pattern MEMBER = Pattern.compile("\\b[A-Z]\\w*\\.[a-z]\\w*\\b");
  private static final Pattern FILE =
      Pattern.compile(
          "(?<![\\w/.-])(?:\\./)?(?:[\\w.-]+/)*[\\w.-]+\\.(?:java|md|json|properties|bat|ps1|gradle|path|auto)\\b");

  // Parse declarations, so a call, comment or similarly named method cannot satisfy a link.
  private static Map<String, Integer> declarations(Path p) throws Exception {
    var result = new HashMap<String, Integer>();
    var compiler = ToolProvider.getSystemJavaCompiler();
    try (var fm = compiler.getStandardFileManager(null, null, null)) {
      var task =
          (JavacTask)
              compiler.getTask(
                  null, fm, null, List.of("-proc:none"), null, fm.getJavaFileObjects(p));
      var unit = task.parse().iterator().next();
      var positions = Trees.instance(task).getSourcePositions();
      for (var type : unit.getTypeDecls())
        if (type instanceof ClassTree c) {
          for (var member : c.getMembers()) {
            String name;
            if (member instanceof MethodTree method) name = method.getName().toString();
            else if (member instanceof VariableTree field) name = field.getName().toString();
            else continue;
            long pos = positions.getStartPosition(unit, member);
            result.putIfAbsent(
                c.getSimpleName() + "." + name, (int) unit.getLineMap().getLineNumber(pos));
          }
        }
    }
    return result;
  }

  private static Path existing(Path p) {
    p = p.normalize();
    assertFalse(p.isAbsolute() || p.startsWith(".."), "Outside repo: " + p);
    assertTrue(Files.exists(p), "Missing guide target: " + p);
    return p;
  }

  private static int location(Path p, String label, Map<Path, Map<String, Integer>> cache)
      throws Exception {
    if (p.toString().endsWith(".properties")) {
      var parts = label.split(" → ");
      assertEquals(p.getFileName().toString(), parts[0]);
      var lines = Files.readAllLines(p);
      for (int i = 0; i < lines.size(); i++)
        if (lines.get(i).replaceFirst("^#\\s*", "").startsWith(parts[1] + "=")) return i + 1;
      throw new AssertionError("Missing key " + label);
    }
    if (!cache.containsKey(p)) cache.put(p, declarations(p));
    var line = cache.get(p).get(label);
    assertNotNull(line, "Missing declaration " + label + " in " + p);
    return line;
  }

  static void check(boolean save) throws Exception {
    var cache = new HashMap<Path, Map<String, Integer>>();
    var symbols = new HashSet<String>();
    var prose = new StringBuilder();
    for (String title : List.of("DEVELOPER", "FIELD_SETUP", "DRIVER")) {
      Path guide = Path.of("docs", title + ".md");
      String old = Files.readString(guide).replace("\r\n", "\n");
      var links = LINK.matcher(old);
      var next = new StringBuilder();
      while (links.find()) {
        String url = links.group(2);
        if (url.startsWith("https://")) continue;
        String[] target = url.split("#", 2);
        Path p = existing(guide.getParent().resolve(target[0]));
        var label = LINE.matcher(links.group(1));
        if (p.toString().endsWith(".java") && !label.matches()) {
          assertEquals(
              p.getFileName().toString().replace(".java", ""),
              links.group(1),
              "Use a class name or a checked Class.member, line N link for " + p);
        }
        if (label.matches()) {
          String name = label.group(1);
          int n = location(p, name, cache);
          symbols.add(name);
          links.appendReplacement(
              next,
              Matcher.quoteReplacement(
                  "[" + name + ", line " + n + "](" + target[0] + "#L" + n + ")"));
        } else if (target.length == 2) {
          assertTrue(
              Files.readAllLines(p).stream()
                  .anyMatch(
                      s ->
                          s.startsWith("#")
                              && s.replaceFirst("^#+ ", "")
                                  .toLowerCase(Locale.ROOT)
                                  .replace(" ", "-")
                                  .equals(target[1])),
              "Missing heading " + url);
        }
      }
      links.appendTail(next);
      if (save) Files.writeString(guide, next);
      else
        assertTrue(
            old.contentEquals(next), "Refresh " + guide + " links with .\\gradlew.bat buttonDocs");
      prose.append(LINK.matcher(old).replaceAll(" ")).append('\n');
    }
    // Controller paths are remote. The two new season files are explicit creation instructions.
    String plain =
        prose.toString().replace('\\', '/').replaceAll("https://\\S+|/home/systemcore/\\S+", " ");
    var paths = FILE.matcher(plain);
    while (paths.find()) {
      String file = paths.group();
      if (Set.of(
              "FieldConstants.java",
              "FieldConstantsProvider.java",
              "src/test/resources/official-2027.json")
          .contains(file)) continue;
      existing(Path.of(file.replace(".local.properties", ".properties")));
    }
    // External library calls and the proposed season bridge have no declaration in this project.
    var calls = MEMBER.matcher(FILE.matcher(plain).replaceAll(" "));
    while (calls.find()) {
      String name = calls.group();
      if (Set.of(
              "RobotState.isUtilityEnabled",
              "NamedCommands.registerCommand",
              "Command.noRequirements",
              "Logger.recordOutput",
              "Logger.getTimestampNanos",
              "FieldConstants.selectedLayout")
          .contains(name)) continue;
      assertTrue(symbols.contains(name), "Link " + name + " to its declaration in a guide");
    }
  }

  @Test
  void referencesResolve() throws Exception {
    check(false);
  }
}
