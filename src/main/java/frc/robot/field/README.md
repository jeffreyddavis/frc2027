# Season geometry

Put the season’s licensed Mechanical Advantage FieldConstants.java here. Start
with the upstream file and change its package to frc.robot.field. Preserve
attribution. Put its layouts under src/main/deploy/apriltags/ with the expected
subdirectories. Adapt imports and generated accessors for the pinned stack.
Add a public no-argument FieldConstantsProvider implementing FieldProvider.
Return FieldGeometry.season with a blue-origin WPILib Field. Keep element names
inside this package. Follow the [adapter example](../../../../../../docs/DEVELOPER.md#when-mechanical-advantage-publishes-the-2027-field) and [independent validation](../../../../../../VALIDATION.md#field-geometry) before use.
