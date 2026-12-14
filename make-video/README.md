# Network signal-strength animation

Create a post-run animation from the scenario positions and the ns-3 link-budget output. Each link is colored by its modeled mean received power (`rx_dbm`); the color scale is shared across all frames. L-band links are solid, Ku-band links are dashed, and simultaneous links between the same nodes are curved apart for visibility.

From the repository root, after running both pipeline profiles in [Delivery 4 Section 9](../uavmesh/deliv4/README.md#9-how-to-run-the-complete-pipeline), create one animation for each run:

```bash
./.vesselenv/bin/python make-video/animate_network.py \
  --nodes sim-out/uavmesh-ideal/default-run/export/nodes.csv \
  --linkbudget sim-out/uavmesh-ideal/default-run/ns3/default_linkbudget.csv \
  --output sim-out/uavmesh-ideal/default-run/ns3/default_network_signal_strength.gif

./.vesselenv/bin/python make-video/animate_network.py \
  --nodes sim-out/uavmesh-ideal/default-run/export/nodes.csv \
  --linkbudget sim-out/uavmesh-ideal/saturated-run/ns3/saturated_linkbudget.csv \
  --output sim-out/uavmesh-ideal/saturated-run/ns3/saturated_network_signal_strength.gif
```

The first animation uses the newly generated placement with default traffic and radio settings. The second uses the same placement with the saturated traffic/radio profile. Both GIFs are saved beside their corresponding ns-3 outputs. If you only need one profile, run only its command. Without `--output`, the script writes `make-video/network_signal_strength.gif`.

The animation has five interpolated frames between each scenario snapshot (67 frames for the sample 12-step run), played at 12 FPS. Node positions and received-power colors interpolate smoothly; links fade in or out when topology changes. A panel on the left shows whole-run latency and throughput by traffic class, mean link ETX by band, and the per-step Ka-band SATCOM availability to Amos-4 (with elevation, range, and status). Latency/throughput are not recorded per radio band or scenario step in these outputs, so they are labeled by traffic class and remain constant through the animation; ETX is averaged from per-link rows in each band. Use `--frames-between 0` for snapshot-only output, or increase it for more temporal smoothness. Override the destination with `--output path/to/animation.gif`; adjust playback speed with `--fps` and resolution with `--dpi`.

The renderer infers matching `*_latency.csv`, `*_lthroughput.csv`, `*_datatransfer.csv`, and `*_linketx.csv` paths from the link-budget filename. Pass `--latency`, `--lthroughput`, `--datatransfer`, or `--linketx` to override individual paths.

SATCOM data is read from `satcom.csv` beside `nodes.csv`; override it with `--satcom path/to/satcom.csv`. If the file is absent, the panel reports SATCOM as unavailable.

The DEM is drawn as a terrain background when `output_hh.tif` is available beside the repository root. The renderer reads `nodes_lla.csv` beside `nodes.csv` to place the geographic raster in the scenario's local ENU coordinates. The updated `losGenerationBands.py` writes this companion file during a new scenario export. Existing exports without `nodes_lla.csv` must be regenerated before using the DEM; the old ENU positions alone do not contain enough information to align a geographic raster. Use `--dem path/to/dem.tif` to choose another geographic-coordinate DEM.

The script requires Python, Matplotlib, Pillow, and (for the DEM overlay) rasterio and NumPy. Use the same Python environment as the simulation pipeline if those dependencies are installed there. The animation uses the per-step mean link-budget signal power, not packet-by-packet fading samples.
