# Licensing and citation

EO Sensor Tower Simulation is copyright 2026 Ekin Berk Ekinci and licensed under
Apache-2.0. This includes the project's udp_rtp implementation, which was developed
with LLM assistance. No third-party implementation source is known to have been
copied into udp_rtp. RTP and RFC 4175 are the standards it implements; their
specifications are not bundled with the code. See [LICENSE](../../LICENSE) and
[NOTICE](../../NOTICE).

## Webots and model assets

The source archive does not include Webots binaries, downloaded PROTOs, meshes
or textures. Webots itself is Apache-2.0, but its model assets can have different
terms. Mavic, Pioneer, Floor and background models carry separate Cyberbotics
Webots Assets notices. Those files are downloaded for local use in Webots and
keep their original notices; the project's Apache-2.0 license does not relicense
them.

The animated Mavic is generated under the ignored protos/generated directory
from checksum-pinned upstream source. The generated file keeps the upstream
license and the notice describing the modifications.

The adapted worlds/moving_cars.wbt contains the numeric scene layout and asset
references from Webots projects/vehicles/worlds/city.wbt at commit
177f893596c338bec88095ecf6c513e3847b19f1. Its header records the source and project
changes. [Asset provenance](asset-provenance.md) lists the model notices and
source hashes. The full asset-license URL was unavailable during that review;
check the original asset terms before redistributing any stock model files.

## Python dependencies

PyYAML 6.0.3 uses the MIT license. NumPy 2.5.4 uses BSD-3-Clause, with additional
notices for libraries included in its binary wheels. These dependencies are
installed through pip and are not vendored here. Their distributed license
texts apply to those packages.

## Vendored JavaScript

The offline tracking report (`scripts/analyze_tracking.py` writes `report.html`)
inlines Apache ECharts 6.1.0 from `third_party/echarts/echarts.min.js`. ECharts
is Apache-2.0, copyright The Apache Software Foundation; it embeds parts of d3.js
under BSD-3-Clause. The upstream `LICENSE`, `NOTICE` and `LICENSE-d3` are kept
next to it, the root [NOTICE](../../NOTICE) repeats the ECharts notice, and
`third_party/echarts/README.md` records the npm source, its sha512 integrity and
the file hashes (checked by a test). A generated report contains the ECharts code
and so carries the same terms.

## Citation

If you use this software in a paper, please cite Ekin Berk Ekinci,
*EO Sensor Tower Simulation*, and include the version, commit or source archive
SHA-256 you used. [CITATION.cff](../../CITATION.cff) provides the citation metadata.
Citation is appreciated, but is not an additional license condition. No DOI or
published release is currently listed.

Sources: [Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0),
[Apache ECharts](https://echarts.apache.org/),
[Webots license](https://github.com/cyberbotics/webots/blob/R2025a/LICENSE),
[Mavic model notice](https://github.com/cyberbotics/webots/blob/R2025a/projects/robots/dji/mavic/protos/Mavic2Pro.proto),
[GitHub citation files](https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/customizing-your-repository/about-citation-files).
