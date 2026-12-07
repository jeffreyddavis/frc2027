# Pinned Commands v3 fork

Unmodified downloads and SHA-256 digests

* [PathplannerLib-java-2027.0.0-alpha-7-commandsv3-2-sources.jar](https://raw.githubusercontent.com/JosephTLockwood/pathplanner/vendordep/repo/com/pathplanner/lib/PathplannerLib-java/2027.0.0-alpha-7-commandsv3-2/PathplannerLib-java-2027.0.0-alpha-7-commandsv3-2-sources.jar) `5032b9d980440abae4d741f86461e9ce65597c51bcb603f8661bdb689c36077f`
* [PathplannerLib-java-2027.0.0-alpha-7-commandsv3-2.jar](https://raw.githubusercontent.com/JosephTLockwood/pathplanner/vendordep/repo/com/pathplanner/lib/PathplannerLib-java/2027.0.0-alpha-7-commandsv3-2/PathplannerLib-java-2027.0.0-alpha-7-commandsv3-2.jar) `91ccc9bbf07c15ce684dc7bf65e61ccc803316a12fd0093447e5204958fb8b69`

The [fork license](https://github.com/JosephTLockwood/pathplanner/blob/v2027.0.0-alpha-7-dev-12/LICENSE) permits redistribution under MIT. See LICENSE. The embedded org.json.simple code is covered by [Apache 2.0](https://github.com/fangyidong/json-simple), included alongside it. The Gradle task removes the upstream GraphController classes from the runtime copy. Our compatible replacement uses PPHolonomicDriveController with P = 5, retaining the fork's graph routing, events and wheel setpoint generation. On upgrade recheck the binary interface, field conversion, licenses and both simulation builds.

Drop the GraphController replacement and Gradle filtering when migrating to
official PathPlannerLib. Revalidate controller hooks, coordinates and feedforward.
