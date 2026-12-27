# Season geometry

Put the season’s licensed Mechanical Advantage FieldConstants.java here. Start
with the upstream file and change its package to frc.robot.field. Preserve
attribution. Put its layouts under src/main/deploy/apriltags/ with the expected
subdirectories. Adapt imports and generated accessors for the pinned stack.
Add a public no-argument FieldConstantsProvider implementing FieldProvider.
Pass a native beta WPILib Field to FieldGeometry.season. Its JSON and getTags()
stay centered with +X toward blue. FieldGeometry sets the blue corner as the
origin for getTagPose() on load and replay. Never pre-flip the layout for red. Keep element names
inside this package. Follow the [adapter example](../../../../../../docs/DEVELOPER.md#part-13-when-mechanical-advantage-publishes-the-2027-field) and [independent validation](../../../../../../VALIDATION.md#field-geometry) before use.

Override `FieldProvider.symmetry()` for a mirrored season. The default is
`ROTATIONAL`. A local `fieldSymmetry=rotational` or `fieldSymmetry=mirrored`
takes precedence. Verify `Setup/Symmetry` and `Field/Symmetry`. Replay uses
the recorded setting. Older recordings default to rotational. Red always
faces back toward blue. Mirroring changes the auto geometry while the driver's
forward and left remain relative to the station wall.
