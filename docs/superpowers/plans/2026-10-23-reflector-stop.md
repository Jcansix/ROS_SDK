# Reflector stopping implementation

**Goal:** Track the ground projection of the corner reflector on route16→0, 0→8m. The reflector is0.39m behind camera center and0m lateral in vehicle axes. Observe next physical Tag for each stop except final0, which uses odometry only as explicitly chosen by user.

**Architecture:** Add explicit mapping separating target station ID from observed ID. Preserve legacy direct-Tag reference mode for tests/old data; configure new reflector mode with separate reference file and metadata. Reference orientation is taught while reflector is over its target and camera sees the next Tag; current metric displacement is calculated using camera extrinsics, reflector offset and0.5m Tag spacing. Final stop confirms standstill and bounded odometry error, labels verification as odometry_only, and never claims visual precision.

## Constraints

- Target16 observes15; target15 observes14; … target1 observes0; target0 has no observation or reference requirement.
- Camera installation already confirmed: forward0.20m, height0.24m, down30deg. Offset camera→reflector in base horizontal axes=(-0.39,0)m, not optical axes or slant distance.
- Straight planar route,0.5m spacing, cruise0.2m/s, intermediate dwell5s, terminal persistent stop.
- No live driving without a new execution instruction. Existing motor-free sensor setup can be restarted.
- New references must reject old same-ID station files and inconsistent spacing/offset/mapping. Teach only16 targets; do not fabricate endpoint0 reference.

## Steps

1. Tests then implementation: layout mapping and metadata, reflector geometry with tilted camera and yaw lever arm. Expected centered next Tag horizontal camera distance0.11m; forward error positive means shorten the next segment.
2. Tests then implementation: final odometry-only state completion, post-braking distance/corridor check, status with separate observation ID and verification source. Missing intermediate observation still faults. Full route tests must cover all16 travels.
3. Mission adapter: load only mapped references, choose current expected observation and convert to reflector error. Do not allow another visible Tag to satisfy expected target.
4. Teach adapter/CLI: prompt target+observation, save under target with explicit observation metadata; skip terminal target0, enforce geometry consistency and new reference file. Preserve backup/cancel/resume behavior.
5. Extend synthetic ROS tests for mapping and final unobserved endpoint, run local tests/review, deploy/build and isolated tests on robot if online. Start only sensor environment; log limits and updated collection command.
