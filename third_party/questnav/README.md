QuestNav Java source is pinned to upstream commit [172dc43](https://github.com/QuestNav/QuestNav/tree/172dc43ffe031f7d20539936d8a21fbff3b7f67a/questnav-lib) under the included MIT license. No published 2027 vendordep was available. Compile these sources with the robot's WPILib 2027.1-1.0-beta and QuickBuf runtime. The beta migration required no client changes. The robot sends a blue-origin pose with the mount applied. Relative tracking stays in that frame. The client still uses seconds from Timer and converts NT nanoseconds once. To refresh, copy upstream questnav-lib/src/main/java, regenerate Commands and Data using the upstream reusable-build-proto-java workflow (protoc 23.4, QuickBuf 1.4, gen_descriptors=true, indent=4), and update the local BuildConfig.APP_VERSION shim. Replace this source directory with the official vendordep once verified.

## Upgrade QuestNav

1. Evaluate the headset and Java release together. Record the exact revision and
   license. Default -Pquestnav=vendored compiles the pinned sources and adapter.
   Refresh the generated protobuf classes and BuildConfig shim as described above
   when replacing source. Keep device calls inside QuestIOVendored.
2. For an official release, install its vendordep, remove the old sourceSets srcDirs
   entry and obsolete shim and generated classes. Implement QuestIOVendordep in
   src/questVendordep/java/frc/robot and select vendordep. This slot deliberately
   fails configuration until implemented. Migrate the client tests. Keep off working.
3. Verify server epoch, units, latency and reset acknowledgement against VALIDATION.md.
   Check robot-to-headset mount direction and inverse with known translations and turns.
4. Mark only independently localized blue-field AprilTag frames absolute. The current
   adapter leaves every flag false. Verify confidence, disabled seeding and relative
   drift separately. Confirm robot pushes cannot become circular absolute evidence.
5. Run validate.ps1, including the off build, finite simulation and replay. Repeat
   hardware disconnect, reset and moving residual checks before competition.
