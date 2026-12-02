# Included examples

The source examples are project-owned inputs from the Elastic desktop
release. The older 2D project is a byte-identical copy of a fixture in the
release qualification inputs. The snapshot includes its authored model,
which can be opened and resaved with a current build.

- [Cloth material request](../examples/material_cloth.request)
- [Live 3D material baseline](../examples/live3d/material_baseline.cms)
- [Live 3D Earth-gravity drop](../examples/live3d/drop_earth.cms)
- [Live 3D offset support](../examples/live3d/supported_offset.cms)
- [Legacy 2D mixed contact](../examples/legacy/mixed_contact.cms)

For an isolated Live 3D save and reopen, use the source-built application.
The test suite compares a resumed run to continuous execution.

```sh
make BUILD_PROFILE=headless
mkdir -p build/example/{runtime,input,output,projects}
build/headless/bin/connected_mechanics_sim --headless \
  --runtime-root build/example/runtime --input-root build/example/input \
  --output-root build/example/output --project-root build/example/projects \
  --live-3d-open examples/live3d/material_baseline.cms \
  --live-3d-steps 3 --live-3d-save build/example/baseline.cms
```

Open the saved `build/example/baseline.cms` with `--live-3d-open` in a fresh
process to continue from that state.
