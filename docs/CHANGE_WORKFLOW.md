# Code Change Workflow

This workflow is intended for a developer who edits code in Android Studio and uploads files through the GitHub website.

## Every code change

1. Before editing, make sure the current working code is saved in Android Studio.
2. Make one logical change at a time where practical.
3. Build the TeamCode project in Android Studio. Record whether the build passed or failed.
4. Test the change on the robot when it is safe and practical. Do not describe a change as robot-tested if it was only compiled.
5. In GitHub, upload the changed files using **Add file → Upload files**. Preserve their existing repository paths.
6. Use a descriptive commit message.
7. Update `CHANGELOG.md` under `[Unreleased]`: describe what changed, which files were affected, and why.
8. If a physical test was performed, add a dated entry to `TESTING_LOG.md`.
9. If hardware names, wiring, orientation or calibration changed, update `ROBOT_CONFIGURATION.md`.

## Commit message format

Use one of these prefixes:

- `feat:` new functionality
- `fix:` bug fix
- `refactor:` code restructuring without intended behavior change
- `docs:` documentation
- `test:` tests or test documentation
- `config:` hardware or tuning configuration

Examples:

- `feat: add vision-assisted aiming`
- `fix: correct drivetrain encoder sign`
- `refactor: separate intake control`
- `config: update IMU hub orientation`

## When to create a release

Create a GitHub Release only when a meaningful milestone is complete:

1. Build the project successfully.
2. Complete the relevant robot tests.
3. Move the finished entries from `[Unreleased]` into a dated version section in `CHANGELOG.md`.
4. Create a matching Git tag, such as `v1.1.0`.
5. Summarize the changes and known limitations in the Release notes.

Never overwrite or delete old release tags to make the version history look cleaner.

## Important upload check

When uploading through the website, check the destination path and review the changed-file list before committing. Upload all files required by the change, not only one Java file if related classes or configuration files were also modified.
