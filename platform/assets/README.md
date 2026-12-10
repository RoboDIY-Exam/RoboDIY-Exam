# Assets

The simulator image carries every asset a scene may use, so no episode needs the network. `fetch_assets.py` downloads
them from their creators' official endpoints while the image is built; this repository redistributes none of them.

| Folder in the image (`/opt/robodiy/assets/`) | What | Licence |
|---|---|---|
| `robodojo/Assets/Robots/franka`, `robodojo/Assets/Material/material_0564` | the Franka Panda USD and a brick texture, from the [RoboDojo dataset](https://huggingface.co/datasets/RoboDojo-Benchmark/RoboDojo) | Apache-2.0 |
| `textures/` | Poly Haven HDRIs and textures, ambientCG Metal009 and Metal029 | CC0 |
| `nvidia/` | the NVIDIA Isaac Sim 5.1 content in `nvidia_assets.txt` (sky HDRIs, SimReady props) and everything it references | NVIDIA Isaac Sim additional software and materials terms |
| `generated/` | procedural images made at build time (`robodiy_sim/backdrop_textures.py`) | this repository's |

A scene refers to them through `robodiy_sim.author` (`S.TEX`, `S.SKIES`, `S.SIMREADY`, `S.ISAAC_ROOT`, `S.GENERATED`)
and `robodiy_sim.paths.ROBODOJO`. To add an asset, add its source to `fetch_assets.py` or `nvidia_assets.txt` in a
platform pull request that names its licence; `MANIFEST.json` in the image records the sha256 of every file.
