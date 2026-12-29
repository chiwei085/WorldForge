# Development

## Build

WorldForge is C++23 modules, built with [mcpp](https://github.com/mcpp-community/mcpp). The
third-party stack (OpenCV, PCL, RTAB-Map core, Boost) is built from source by the same toolchain
through the index in `third_party/index`.

```sh
mcpp build --release
mcpp run --release wf -- --help
```

## Checks, and when each is needed

| Command | When | What it runs |
|---|---|---|
| `tools/check.sh` | Before every commit | Formatting, unit tests, CLI checks, and OpenUSD validation of the writers' output on hand-built scenes when the `pxr` module is installed (`pip install usd-core`). |
| `WF_TEST_DB=/path/to/rtabmap.db tools/check.sh` | After changing the pipeline, to run it on a real map | All of the above, then DB inspection, reconstruction, USD inspection, preview, residual, comparison and OpenUSD validation. |
| `OMNI_KIT_ACCEPT_EULA=YES <isaac-sim python> tools/isaac_check.py scene.usda` | After changing the colliders or the USD physics; needs Isaac Sim | Boxes dropped on the floor must rest on it. |
| `tools/package.sh && tools/smoke.sh` | After changing packaging or the dependencies; needs docker | Builds the release artifacts and runs them in other distributions. |

## CI and releases

CI runs `tools/check.sh` (failing, not skipping, when a tool is missing), `tools/package.sh` and
`tools/smoke.sh` on every push, for x86-64 and AArch64, inside an image that already holds the compiled
third-party stack (`tools/ci/Dockerfile`; rebuilt only when the dependencies change). CI runs the
released programs on CentOS 7, Rocky 8, Debian 11, Ubuntu 20.04, 22.04 and 24.04, Fedora, openSUSE
Leap, Arch and Alpine.

Pushing a tag `v<version>` that matches `mcpp.toml` publishes the tested artifacts as a GitHub release.

## Maintaining the dependencies

- `tools/rtabmap-smoke/`: a minimal mcpp project that links RTAB-Map from the index and opens a
  database (`mcpp run -- <map.db>`), to check the dependency package on its own.
- `tools/refbuild/`: builds the third-party stack with CMake and mcpp's toolchain
  (`build.sh [pkg...]`), and generates the `third_party/index` recipes from that build
  (`gen_mcpp.py [pkg...]`). The CI image does this on architectures the index does not describe
  (`tools/ci/regenerate.sh`).
