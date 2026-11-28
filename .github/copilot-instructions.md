# Copilot instructions

This is a WPILib 2027 SystemCore robot project (Java 25, Commands v3, FTC-style opmodes).
Before working, load the `systemcore-robot-codebase` skill (`.github/skills/systemcore-robot-codebase/SKILL.md`)
for architecture, conventions, and current status.

## Required after every code change
1. Run the build and unit tests: `./gradlew test --offline`.
   - The task is not done until this reports `BUILD SUCCESSFUL`. Fix any failures you caused.
   - Stack traces mentioning `IllegalStateException: boom` are expected test output.
   - Add or update unit tests for new or changed behavior.
2. Update `.github/skills/systemcore-robot-codebase/SKILL.md` when the change affects architecture,
   public APIs, conventions, package layout, or project status. Always refresh its **Current status**
   section (done / open / caveats / next steps) and its "Last updated" date.

Documentation-only changes do not require running tests.
