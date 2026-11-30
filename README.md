# Rebuilt
2026 FRC Repo - Rebuilt

## GitHub Codespaces

On GitHub, select **Code → Codespaces → Create codespace** on a branch with
the dev container configuration. Open the codespace in your browser or VS Code.
The container uses Java 17 and runs `./gradlew build` on creation to download
WPILib 2026.2.1 and vendor dependencies, build the robot code, and run tests.
The WPILib extension installs the first time VS Code connects. You can rerun
the installer with `bash .devcontainer/install-wpilib-extension.sh` from the
VS Code terminal. Reload the window to find the WPILib commands if needed.

Use `./gradlew build` to rebuild or `./gradlew test` to run the tests. Deploy to
the roboRIO from a computer connected to the robot network. Run the graphical
simulation from a local WPILib installation.
