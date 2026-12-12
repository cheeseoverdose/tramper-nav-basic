<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->
# Test height grids

A small height grid file ([docs/spec/navigate.md](../../../docs/spec/navigate.md) 9.2) for the simulator's map
screens: the country about the simulator's place in New Zealand (`nav:nz`, below Whakapapa on Ruapehu). The UI
gallery's `nav_map_contours*` screens, the `Nav contour lines` flows of `tests/host/uiFlowTest.c` and
`tests/host/topoWriteClientTest.py` read it.

Height grid files are named `.topo`, not `.bin`: they are no firmware image, and the tree ignores `*.bin`.

| File | Content |
|---|---|
| `whakapapa.topo` | Topo50 sheets BH34 and BJ34 (24 km by 72 km): the base grid (160 m) over both, the fine grid (32 m) within 2 km of the simulator's place. 300 base tiles, 32 fine tiles, 39,478 bytes. Past the two sheets it has no ground: the map there has no lines |
| `near.csv` | That place, as `tools/gen_topo.py --near` takes it |

Made with:

```
make -C tests/host topoTool
python3 tools/gen_topo.py --out tests/data/topo/whakapapa.topo --sheets BH34,BJ34 --near tests/data/topo/near.csv
```

The file changes when the code does (`core/navigate/topo_code.h`): make it again then, and the gallery after it.

The heights are from the New Zealand Contour-Interpolated 8m DEM, Toitū Te Whenua Land Information New Zealand,
licensed [CC BY 4.0](../../../LICENSES/CC-BY-4.0.txt). `whakapapa.topo` is derived from it (reduced to the two grids
and coded) and is under the same license.
