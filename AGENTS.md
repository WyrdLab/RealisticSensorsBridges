# AGENTS.md — RealisticSensorsBridges

Instructions for coding agents (and people) working in this repository.

## What this is

Two Unreal Engine plugins that connect RealisticSensors (RS) to other systems. RS stays free of ROS and Tempo:
each bridge depends on RS, never the other way round, and the two do not depend on each other (`README.md`).

| Plugin | What | Builds on |
|---|---|---|
| `RealisticSensorsROS` | RS output as ROS 2 messages: the `ros` output sink, over TempoROS | a stock UE 5.9 |
| `RealisticSensorsTempo` | RS follows Tempo's geographic date, time and place (RS ADR-0037) | only an engine with Tempo's patched UnrealBuildTool |

## Build and test

There is no standalone build. The plugins are compiled by a host UE project that also holds RS (and TempoROS, for
the ROS bridge). Their home is the RealisticSensorsTestbed project, which holds this repo at
`Plugins/RealisticSensorsBridges/`; its `AGENTS.md` and `README.md` give the build command and the test run.
The testbed keeps `RealisticSensorsTempo` disabled, because Tempo's modules do not build on a stock engine.

- `RealisticSensorsROS`'s automation tests are the `RealisticSensorsROS.*` group
  (`RealisticSensorsROS/Source/RealisticSensorsROS/Private/Tests/`). The testbed's C++ suite,
  `Automation RunTests RealisticSensors+Tempo.ROS+SceneManifest`, runs them with RS's tests, and TempoROS's own
  `Tempo.ROS` group beside them.
- `RealisticSensorsROS.Transport.RosIsInitialized` fails, by design, when TempoROS cannot start ROS (its
  third-party libraries missing: the testbed `README.md`, "Clone").
- `RealisticSensorsTempo`'s tests are the `RealisticSensorsTempo.Tempo.*` group. They run only in a project where
  Tempo builds, so the testbed's suite does not run them.
- The public headers (`*/Source/*/Public`) are in the testbed's C++ docs check (`tools/lanes/check_cpp_docs.py`).

## Conventions

- **Pins, not branches.** A host project pins this repo by commit. Both plugins are written against a specific RS
  commit: pin this repo and RS together, and move them together.
- **Commit by path, never `git add -A`:** agents share these trees. Line endings are LF (`.gitattributes`).
- **One engine user at a time.** Before a build or a test run, check that no editor, UnrealBuildTool, `cl` or
  `link` process is running.
- **Decisions:** a sensor, thermal or capture decision is an RS ADR (RS `docs/adr/`); one about how the pieces fit
  together is a testbed ADR. Cite ADRs by number at the code they bind.
- **Markers at the code line:** `TODO(scope):` planned work · `FIXME:` known bug · `DEBT:` a deliberate shortcut
  (say what the proper version is) · `HACK:` fragile but necessary (say why) · `Ref:` a citation for a formula or
  constant · `NOTE:` a non-obvious truth. Delete the marker in the commit that pays it off.
- **Docstrings:** C++ uses `/** */` with `@param`/`@return` on public API.
- **Commits:** small and logical; refactors in their own commits.
