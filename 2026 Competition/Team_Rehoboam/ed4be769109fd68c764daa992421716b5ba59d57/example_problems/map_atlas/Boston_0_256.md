# Boston_0_256

- Domain: `city.domain`
- Source map: `city.domain/maps/Boston_0_256.map`
- Render: ![Boston_0_256](Boston_0_256.svg)

## Geometry Summary

- Dimensions: `256 x 256`
- Traversable cells: `47768` / `65536` (72.89%)
- Connected components: `28`
- Largest component size: `47651`
- Cell degree distribution: `deg1=209`, `deg2=3469`, `deg3=2125`, `deg4=41944`
- Articulation bottlenecks: `256`
- Example instance: `city.domain/bos-example_600.json`
- Example team size: `600`
- Example agent counter: `3`
- Example task reveal multiplier: `1.5`
- Example agent density over traversable cells: `0.013`

## Structural Hotspots

- 1. cells x[56,63] y[48,55] | hotspot score 116 | traversable cells 19
- 2. cells x[120,127] y[184,191] | hotspot score 107 | traversable cells 14
- 3. cells x[248,255] y[112,119] | hotspot score 97 | traversable cells 11
- 4. cells x[40,47] y[48,55] | hotspot score 90 | traversable cells 20
- 5. cells x[240,247] y[48,55] | hotspot score 76 | traversable cells 20
- 6. cells x[248,255] y[104,111] | hotspot score 73 | traversable cells 19

## Task-Length Snapshot

- Example task count inspected: 3600
- Total Manhattan route length: p50=164, p90=291, p99=384
- Errand count per task: min=2, max=2, unique=[2]

## Expected Runtime Risks

- Road-network geometry concentrates traffic at intersections, bridges, and sparse connectors.
- Long trips amplify assignment mistakes because rerouting is expensive in wall-clock time.
- Region-aware balancing and stable directional guidance usually matter more than micro deadlock repair.

## Interpretation Notes

- Hotspot score combines articulation impact and low-degree corridor concentration.
- This report is geometry-driven: it highlights where traffic is structurally likely to compress, not where a specific solver already failed.
- Large open maps can still perform poorly even with few hotspots if task assignment creates too much crossing flow.
