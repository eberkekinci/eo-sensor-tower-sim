# Asset provenance

The project's source code is licensed under Apache-2.0. Webots downloads the
referenced models, meshes and textures locally; they keep their own notices and
are not included in the source archive. See [licensing](licensing.md).

## Aircraft variant

`scripts/build_animated_mavic.py` transforms the upstream R2025a
`projects/robots/dji/mavic/protos/Mavic2Pro.proto` into a graphics-only propeller
variant. Upstream source SHA-256:

```text
36b9bbd35b8ccd0ae6b3099ccaa9207e6858311601ac7a1aa4e8042acb2e84dd
```

The generated PROTO retains original notices and modification provenance.
Physics, collision geometry and scripted airframe motion are unchanged.
`.local/assets/` and `protos/generated/` stay ignored. Other aircraft/robot
model references retain their source revisions in the worlds/generated file.

## City adaptation

`worlds/moving_cars.wbt` adapts numeric scene layout and asset references from
Webots `projects/vehicles/worlds/city.wbt` at commit
`177f893596c338bec88095ecf6c513e3847b19f1`. Its header records upstream
provenance and project modifications: 8 ms timing, EO operator/tower and the
common scene Supervisor. Original world SHA-256:

```text
aa5e0afd4ce93614c3a1d6295038b3c21e2a35168e5b180918c80bcc2c14cf85
```

The matching installed `city_net` files are read from the simulator and are not
redistributed:

| File | SHA-256 at the validated build |
|---|---|
| `sumo.net.xml` | `8654ec493c468b66ddbda6791bd59f18b4d4856ea2bae79aede0178d3bd4ee22` |
| `sumo.rou.xml` | `8f303cad6b019a77c54ebe560133cba097ef65eb89f08b1fa6ff870f4cc8136a` |
| `sumo.sumocfg` | `c834e5b27fad5bf3a9c520b112db9c8e6f7001d22609577d2ca25f58b9b1ce14` |

The launcher records the actual network and route hashes per run. The stock
routes introduce cars every two seconds; traffic density depends on the
configured active cap and elapsed simulation time.

## Stock model notices

The model PROTO headers list the following terms. Resources used by those
models also keep their individual notices:

| Referenced model/interface | Header notice |
|---|---|
| BMW X5, Toyota Prius, Range Rover Sport SVR, Pedestrian, SumoInterface | Cyberbotics assets, licensed for Webots use |
| Tesla Model 3 | CC BY 4.0 |
| Mercedes-Benz Sprinter | Apache-2.0 |
| Stock SUMO supervisor source | Apache-2.0 |

The asset-license URL named by upstream headers returned 404 during review.
Keep the original references and notices, and check the asset terms before
redistributing stock PROTOs, meshes or textures. SUMO 1.18.0 is installed
separately and reports EPL-2.0; it is not bundled.

Sources: [Webots source license](https://github.com/cyberbotics/webots/blob/R2025a/LICENSE),
[selected Webots revision](https://github.com/cyberbotics/webots/tree/177f893596c338bec88095ecf6c513e3847b19f1),
[asset notice URL](https://cyberbotics.com/webots_assets_license).
