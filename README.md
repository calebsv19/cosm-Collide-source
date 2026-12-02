# Cosm Collide

Collide is an interactive 2D and 3D rigid-body collision simulator. Explore
contact, restitution and friction in the viewer, run deterministic headless
scenarios, or inspect the supplied procedural mesh demonstrations.

This source snapshot corresponds to Collide 0.2.1. The command-line executable
keeps its established name, `ball_bounce_sim`.

## Build on Apple Silicon macOS

Install Xcode Command Line Tools, GNU Make, Python 3.10 or newer, and the native
dependencies. With Homebrew, the dependency packages are:

```sh
brew install pkgconf sdl2 sdl2_ttf vulkan-loader vulkan-headers molten-vk
```

Extract the snapshot to a physical path without spaces. Run these commands from
the source directory:

```sh
curl --fail --location \
  https://codeload.github.com/calebsv19/cosm-fabriC/tar.gz/45e207fa848412edb67c63b48998ec65e9450c1b \
  --output fabric-inputs.tar.gz
curl --fail --location \
  https://codeload.github.com/calebsv19/cosm-Struct-source/tar.gz/093947835d0c109c4d96628998c9d3137e167505 \
  --output struct-inputs.tar.gz
python3 tools/prepare_dependencies.py \
  --fabric fabric-inputs.tar.gz --struct struct-inputs.tar.gz --output dependencies
make
make test
```

The dependency tool selects and hashes the exact 229 shared files listed in the
release manifest. The archives can be prepared on a connected machine and
used offline. `make` builds with Clang and uses the included public fisiCs
compatibility header. Build products go under `build/working`.

## Run

```sh
./build/working/clang/ball_bounce_sim
./build/working/clang/ball_bounce_sim --validate-scenarios
./build/working/clang/ball_bounce_sim --headless-summary=impact-gauntlet
make run-headless-smoke
```

To inspect the included box mesh and read back a saved run, follow the
[collision quick start](docs/collision_quick_start.md).

Run the viewer from the source directory so it can resolve its bundled
demonstration assets. Use `BALL_BOUNCE_SIM_RUNTIME_ROOT` to select a separate
directory for saved scenes and random-world reports.

The standalone checks cover the viewer, bundled mesh demos, headless scenarios
and local C contracts. Fresh STL preparation and historical replay use
additional desktop distribution inputs. This snapshot contains source,
third-party notices, shaders and demonstration data.

## Licensing

First-party source and project-owned demonstration assets use [Apache-2.0](LICENSE).
See [NOTICE](NOTICE) for dependencies, [asset provenance](docs/assets.md)
for the included geometry, and [SOURCE.json](SOURCE.json) for exact inputs.
