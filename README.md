# Cosm Elastic

Elastic is a desktop simulator for connected mechanics. It includes 2D
rigid and deformable systems, cloth and spring models, and interactive 3D
cloth and contact examples. This standalone source distribution is based on
the Elastic 0.1.1 private desktop release.

## Build on Apple Silicon macOS

Install Xcode Command Line Tools, Make, Python 3.10 or newer and these
Homebrew packages:

```sh
brew install pkgconf sdl2 sdl2_ttf vulkan-loader vulkan-headers molten-vk
```

From the extracted source directory, use the exact public inputs below.
Use a physical checkout path without spaces.

```sh
curl -fL https://codeload.github.com/calebsv19/cosm-fabriC/tar.gz/60084f90564105983c7c74e862a299d8b6775347 -o fabric-base.tar.gz
curl -fL https://codeload.github.com/calebsv19/cosm-fabriC/tar.gz/45e207fa848412edb67c63b48998ec65e9450c1b -o fabric-supplement.tar.gz
curl -fL https://github.com/calebsv19/cosm-Collide-source/releases/download/v0.2.1/collide-source-v0.2.1-reviewed.tar.gz -o collide-source-v0.2.1-reviewed.tar.gz
python3 tools/prepare_dependencies.py --fabric-base fabric-base.tar.gz \
  --fabric-supplement fabric-supplement.tar.gz --collide collide-source-v0.2.1-reviewed.tar.gz
make
make BUILD_PROFILE=headless test test-live3d-source
```

The dependency tool verifies the selected bytes before installing them.
The build compiles and checksums the Live 3D library from source. The
application checks the library against that build's expected checksum.
Build and test output go under `build/`.

## Run

- `make run` opens the desktop viewer.
- `make BUILD_PROFILE=headless run-headless` runs the windowless smoke test.
- The source examples include a cloth request, three authored Live 3D
  scenarios and one legacy 2D project. See [examples](docs/examples.md).

Install `vulkan-validationlayers` for the optional native
`make vulkan-rollout-self-test` target. The test exercises the viewer,
resize and backend restart, and writes its captures under `build/`.

The desktop source build uses published Collide 0.2.1 inputs for Live 3D.
The app's exact 2D binary checkpoints are tied to their source and ABI
fingerprint. Use an authored project to move a model across builds.
Independent worker distributions, fleet jobs and packaged review catalogs
are separate release surfaces.

## License

Elastic's first-party desktop source and included project-owned examples
use [Apache-2.0](LICENSE). See [NOTICE](NOTICE) for upstream attribution
and [SOURCE.json](SOURCE.json) for exact source and dependency pins.
