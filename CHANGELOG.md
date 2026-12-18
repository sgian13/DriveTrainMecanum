# GRoboDivers FTC — Changelog

This file records meaningful changes to the robot code. Newest entries go first.

## [Unreleased]

### Added
- Added the FTC development-history documentation system.

### Changed
- No code changes are recorded by this documentation setup.

### Fixed
- No fixes are recorded by this documentation setup.

### Removed
- Nothing removed.

### Testing
- Documentation setup only. The robot code has not been built or tested as part of this change.

---

## How to record a change

For every meaningful code update, add an entry under `[Unreleased]`:

- **Added** — new functionality or files.
- **Changed** — modified existing behavior or configuration.
- **Fixed** — corrected a bug.
- **Removed** — deleted functionality.
- **Testing** — build result and physical robot test result.

Include the affected file paths and the reason for the change. Do not mark a feature as tested unless it was actually tested.

## Versioning

Use semantic versioning for deliberate, tested milestones:

- **MAJOR** (`2.0.0`) — incompatible or major robot-code redesign.
- **MINOR** (`1.1.0`) — new subsystem or significant functionality.
- **PATCH** (`1.0.1`) — backward-compatible bug fix or small improvement.

Do not create a release just because a commit was made. Create a GitHub Release only for a meaningful milestone that has been built and tested.
