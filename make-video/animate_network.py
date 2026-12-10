#!/usr/bin/env python3
"""Render a post-run network animation with link colors mapped to received power."""

import argparse
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.colors import Normalize
from matplotlib.lines import Line2D
from matplotlib.patches import FancyArrowPatch
from matplotlib.cm import ScalarMappable


def read_csv(path: Path, required_columns: set[str]) -> list[dict[str, str]]:
    try:
        with path.open(newline="", encoding="utf-8-sig") as source:
            reader = csv.DictReader(source)
            columns = set(reader.fieldnames or [])
            missing = required_columns - columns
            if missing:
                raise ValueError(f"{path}: missing columns: {', '.join(sorted(missing))}")
            return list(reader)
    except OSError as exc:
        raise ValueError(f"cannot read {path}: {exc}") from exc


def number(row: dict[str, str], column: str, path: Path) -> float:
    try:
        value = float(row[column])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"{path}: invalid {column!r} value {row.get(column)!r}") from exc
    if not math.isfinite(value):
        raise ValueError(f"{path}: {column!r} must be finite, got {value}")
    return value


def load_geo_nodes(path: Path, nodes: dict[int, dict[int, tuple[float, float, float]]]):
    rows = read_csv(path, {"step", "node", "lat", "lon", "alt"})
    geo_nodes: dict[int, dict[int, tuple[float, float, float]]] = {}
    for row in rows:
        try:
            step, node = int(row["step"]), int(row["node"])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{path}: step and node must be integers") from exc
        if step not in nodes or node not in nodes[step]:
            raise ValueError(f"{path}: step {step}, node {node} has no matching ENU node")
        if node in geo_nodes.setdefault(step, {}):
            raise ValueError(f"{path}: duplicate node {node} at step {step}")
        lat, lon, alt = (number(row, column, path) for column in ("lat", "lon", "alt"))
        if not -90 <= lat <= 90 or not -180 <= lon <= 180:
            raise ValueError(f"{path}: invalid latitude/longitude for node {node}, step {step}")
        geo_nodes[step][node] = (lat, lon, alt)

    if set(geo_nodes) != set(nodes) or any(
        set(geo_nodes[step]) != set(frame_nodes) for step, frame_nodes in nodes.items()
    ):
        raise ValueError(f"{path}: geographic coordinates must include every node at every step")
    return geo_nodes


def load_dem_layer(dem_path: Path, reference: tuple[float, float],
                   extent: tuple[float, float, float, float]):
    try:
        import numpy as np
        import rasterio
        from rasterio.errors import WindowError
        from rasterio.windows import Window, from_bounds, bounds as window_bounds
    except ImportError as exc:
        raise ValueError("DEM rendering requires rasterio and numpy in the selected Python environment") from exc

    lat_ref, lon_ref = reference
    x_min, x_max, y_min, y_max = extent
    earth_radius_m = 6_371_000.0
    cos_lat = math.cos(math.radians(lat_ref))
    if abs(cos_lat) < 1e-8:
        raise ValueError("cannot map the DEM to ENU near the poles")
    lat_min = lat_ref + math.degrees(y_min / earth_radius_m)
    lat_max = lat_ref + math.degrees(y_max / earth_radius_m)
    lon_min = lon_ref + math.degrees(x_min / (earth_radius_m * cos_lat))
    lon_max = lon_ref + math.degrees(x_max / (earth_radius_m * cos_lat))

    try:
        with rasterio.open(dem_path) as dataset:
            if dataset.crs is None or not dataset.crs.is_geographic:
                raise ValueError(f"{dem_path}: DEM must use a geographic coordinate system")
            if dataset.transform.b != 0 or dataset.transform.d != 0:
                raise ValueError(f"{dem_path}: rotated DEM rasters are not supported")
            bounds = dataset.bounds
            west, east = max(lon_min, bounds.left), min(lon_max, bounds.right)
            south, north = max(lat_min, bounds.bottom), min(lat_max, bounds.top)
            if west >= east or south >= north:
                raise ValueError(
                    f"{dem_path}: DEM coverage does not overlap this scenario; "
                    "check that --dem matches the generated scenario"
                )
            window = from_bounds(west, south, east, north, dataset.transform)
            window = window.intersection(Window(0, 0, dataset.width, dataset.height))
            if window.width <= 0 or window.height <= 0:
                raise ValueError(f"{dem_path}: no DEM pixels cover the scenario")
            scale = min(1.0, 1200 / max(window.width, window.height))
            out_shape = (
                max(1, round(window.height * scale)),
                max(1, round(window.width * scale)),
            )
            image = dataset.read(1, window=window, out_shape=out_shape, masked=True)
            west, south, east, north = window_bounds(window, dataset.transform)
    except (OSError, rasterio.errors.RasterioError, WindowError) as exc:
        raise ValueError(f"cannot read DEM {dem_path}: {exc}") from exc

    to_enu = lambda lon, lat: (
        earth_radius_m * cos_lat * math.radians(lon - lon_ref),
        earth_radius_m * math.radians(lat - lat_ref),
    )
    x_west, y_south = to_enu(west, south)
    x_east, y_north = to_enu(east, north)
    return image, (x_west, x_east, y_south, y_north)


def load_animation_data(nodes_path: Path, budget_path: Path):
    node_rows = read_csv(nodes_path, {"step", "t_s", "node", "x", "y", "z"})
    budget_rows = read_csv(budget_path, {"step", "i", "j", "band", "rx_dbm"})
    nodes: dict[int, dict[int, tuple[float, float, float]]] = {}
    times: dict[int, float] = {}

    for row in node_rows:
        try:
            step, node = int(row["step"]), int(row["node"])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{nodes_path}: step and node must be integers") from exc
        if step < 0 or node < 0:
            raise ValueError(f"{nodes_path}: step and node must be non-negative")
        if node in nodes.setdefault(step, {}):
            raise ValueError(f"{nodes_path}: duplicate node {node} at step {step}")
        t_s = number(row, "t_s", nodes_path)
        if step in times and times[step] != t_s:
            raise ValueError(f"{nodes_path}: inconsistent times for step {step}")
        times[step] = t_s
        nodes[step][node] = tuple(number(row, axis, nodes_path) for axis in ("x", "y", "z"))

    if not nodes:
        raise ValueError(f"{nodes_path}: no node rows found")

    links: dict[int, list[dict[str, object]]] = {}
    powers = []
    for row in budget_rows:
        try:
            step, i, j = int(row["step"]), int(row["i"]), int(row["j"])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{budget_path}: step, i and j must be integers") from exc
        band = row["band"]
        if band not in {"L", "Ku"}:
            raise ValueError(f"{budget_path}: unsupported band {band!r}; expected L or Ku")
        if step not in nodes:
            raise ValueError(f"{budget_path}: step {step} has no matching node positions")
        if i not in nodes[step] or j not in nodes[step]:
            raise ValueError(f"{budget_path}: link {i}-{j} at step {step} references a missing node")
        rx_dbm = number(row, "rx_dbm", budget_path)
        links.setdefault(step, []).append({"i": i, "j": j, "band": band, "rx_dbm": rx_dbm})
        powers.append(rx_dbm)

    if not powers:
        raise ValueError(f"{budget_path}: no link signal-strength rows found")
    return nodes, times, links, min(powers), max(powers)


def load_run_metrics(budget_path: Path, latency_path: Path | None,
                     telemetry_path: Path | None, data_path: Path | None,
                     etx_path: Path | None) -> dict[str, object]:
    prefix = budget_path.name.removesuffix("_linkbudget.csv")

    def default_path(path: Path | None, suffix: str) -> Path:
        return path if path is not None else budget_path.with_name(prefix + suffix)

    def available_rows(path: Path, columns: set[str]) -> list[dict[str, str]] | None:
        if not path.exists():
            return None
        return read_csv(path, columns)

    latency_file = default_path(latency_path, "_latency.csv")
    telemetry_file = default_path(telemetry_path, "_lthroughput.csv")
    data_file = default_path(data_path, "_datatransfer.csv")
    etx_file = default_path(etx_path, "_linketx.csv")

    latency_rows = available_rows(latency_file, {"class", "ship", "count", "mean_ms"})
    telemetry_rows = available_rows(telemetry_file, {"throughput_kbps"})
    data_rows = available_rows(data_file, {"throughput_kbps"})
    etx_rows = available_rows(etx_file, {"band", "etx"})

    def class_latency(rows, traffic_class: str):
        if rows is None:
            return None
        total = next(
            (row for row in rows if row["class"] == traffic_class and row["ship"] == "all"),
            None,
        )
        if total is not None:
            return number(total, "mean_ms", latency_file)
        class_rows = [row for row in rows if row["class"] == traffic_class]
        count = sum(int(row["count"]) for row in class_rows)
        if count == 0:
            return None
        return sum(number(row, "mean_ms", latency_file) * int(row["count"])
                   for row in class_rows) / count

    def throughput(rows, path):
        if rows is None:
            return None
        return sum(number(row, "throughput_kbps", path) for row in rows)

    etx_means = {}
    if etx_rows is not None:
        for band in ("L", "Ku"):
            band_rows = [row for row in etx_rows if row["band"] == band]
            if band_rows:
                etx_means[band] = (
                    sum(number(row, "etx", etx_file) for row in band_rows) / len(band_rows),
                    len(band_rows),
                )

    return {
        "telemetry_latency_ms": class_latency(latency_rows, "telemetry"),
        "data_latency_ms": class_latency(latency_rows, "data"),
        "telemetry_throughput_kbps": throughput(telemetry_rows, telemetry_file),
        "data_throughput_kbps": throughput(data_rows, data_file),
        "etx": etx_means,
    }


def load_satcom(path: Path | None, nodes: dict[int, dict[int, tuple[float, float, float]]]):
    if path is None or not path.exists():
        return None
    rows = read_csv(path, {"step", "available", "elev_deg", "range_m", "reason"})
    records = {}
    for row in rows:
        try:
            step = int(row["step"])
            available = int(row["available"])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{path}: step and available must be integers") from exc
        if step not in nodes:
            raise ValueError(f"{path}: SATCOM step {step} has no matching node positions")
        if available not in (0, 1):
            raise ValueError(f"{path}: available must be 0 or 1 at step {step}")
        if step in records:
            raise ValueError(f"{path}: duplicate SATCOM row for step {step}")
        records[step] = {
            "available": bool(available),
            "elevation_deg": number(row, "elev_deg", path),
            "range_km": number(row, "range_m", path) / 1000.0,
            "reason": row["reason"],
        }
    return records


def render(nodes_path: Path, budget_path: Path, output_path: Path, fps: float, dpi: int,
           frames_between: int, latency_path: Path | None, telemetry_path: Path | None,
           data_path: Path | None, etx_path: Path | None, geo_nodes_path: Path | None,
           dem_path: Path | None, satcom_path: Path | None) -> None:
    nodes, times, links, min_power, max_power = load_animation_data(nodes_path, budget_path)
    metrics = load_run_metrics(budget_path, latency_path, telemetry_path, data_path, etx_path)
    satcom = load_satcom(satcom_path, nodes)
    steps = sorted(nodes)
    node_ids = sorted(nodes[steps[0]])
    if any(sorted(frame_nodes) != node_ids for frame_nodes in nodes.values()):
        raise ValueError(f"{nodes_path}: every step must contain the same node IDs")
    uav_node = max(node_ids)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    norm = Normalize(vmin=min_power, vmax=max_power if max_power > min_power else min_power + 1.0)
    cmap = plt.get_cmap("viridis")
    fig = plt.figure(figsize=(14, 8), constrained_layout=True)
    layout = fig.add_gridspec(1, 3, width_ratios=(1.8, 5.5, 0.22))
    metrics_ax = fig.add_subplot(layout[0, 0])
    ax = fig.add_subplot(layout[0, 1])
    colorbar_ax = fig.add_subplot(layout[0, 2])
    colorbar = fig.colorbar(ScalarMappable(norm=norm, cmap=cmap), cax=colorbar_ax)
    colorbar.set_label("Mean received signal power (dBm)")
    metrics_ax.set_axis_off()

    def format_value(value, suffix: str, decimals: int = 3) -> str:
        return "Unavailable" if value is None else f"{value:.{decimals}f} {suffix}"

    etx_metrics = metrics["etx"]
    etx_lines = []
    for band in ("L", "Ku"):
        if band in etx_metrics:
            mean_etx, count = etx_metrics[band]
            etx_lines.append(f"{band:>2} band  {mean_etx:.3f}  ({count} directed)")
        else:
            etx_lines.append(f"{band:>2} band  Unavailable")
    metrics_text = (
        "RUN METRICS\n"
        "Whole-run aggregates\n\n"
        "LATENCY · MEAN E2E\n"
        f"Telemetry  {format_value(metrics['telemetry_latency_ms'], 'ms')}\n"
        f"Data       {format_value(metrics['data_latency_ms'], 'ms')}\n\n"
        "THROUGHPUT · AGGREGATE\n"
        f"Telemetry  {format_value(None if metrics['telemetry_throughput_kbps'] is None else metrics['telemetry_throughput_kbps'] / 1000, 'Mbps')}\n"
        f"Data       {format_value(None if metrics['data_throughput_kbps'] is None else metrics['data_throughput_kbps'] / 1000, 'Mbps')}\n\n"
        "LINK ETX · MEAN PER DIRECTION\n"
        f"{etx_lines[0]}\n{etx_lines[1]}\n\n"
    )
    if satcom is None:
        metrics_text += "SATCOM · KA / AMOS-4\nUnavailable (no satcom.csv)\n\n"
    else:
        metrics_text += "SATCOM · KA / AMOS-4\n"
    metrics_text += (
        "Latency and throughput are reported\n"
        "by traffic class, not radio band.\n"
        "ETX is grouped by link band."
    )
    metrics_artist = metrics_ax.text(
        0.02, 0.98, metrics_text, transform=metrics_ax.transAxes,
        va="top", ha="left", fontsize=10, family="monospace",
        bbox={"boxstyle": "round,pad=0.7", "facecolor": "#f2f4f7", "edgecolor": "#c8cdd3"},
    )

    all_x = [point[0] for frame_nodes in nodes.values() for point in frame_nodes.values()]
    all_y = [point[1] for frame_nodes in nodes.values() for point in frame_nodes.values()]
    span = max(max(all_x) - min(all_x), max(all_y) - min(all_y), 1.0)
    margin = span * 0.1
    plot_extent = (
        min(all_x) - margin,
        max(all_x) + margin,
        min(all_y) - margin,
        max(all_y) + margin,
    )
    ax.set_xlim(plot_extent[0], plot_extent[1])
    ax.set_ylim(plot_extent[2], plot_extent[3])
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.grid(True, alpha=0.2)

    if dem_path is not None:
        if geo_nodes_path is None or not geo_nodes_path.exists():
            raise ValueError(
                f"geographic node file not found: {geo_nodes_path}; regenerate the scenario "
                "export with the updated losGenerationBands.py to create nodes_lla.csv"
            )
        geo_nodes = load_geo_nodes(geo_nodes_path, nodes)
        reference = geo_nodes[steps[0]][0][:2]
        dem_image, dem_extent = load_dem_layer(dem_path, reference, plot_extent)
        ax.imshow(dem_image, extent=dem_extent, origin="upper", cmap="terrain",
                  alpha=0.48, interpolation="bilinear", zorder=0)

    ax.legend(
        handles=[
            Line2D([0], [0], color="black", linewidth=2, linestyle="-", label="L band"),
            Line2D([0], [0], color="black", linewidth=2, linestyle="--", label="Ku band"),
            Line2D([0], [0], marker="o", color="w", markerfacecolor="#3569a8",
                   markersize=9, label="Ship"),
            Line2D([0], [0], marker="*", color="w", markerfacecolor="#e87522",
                   markersize=13, label=f"UAV (node {uav_node})"),
        ],
        loc="upper right",
        framealpha=0.9,
    )
    dynamic_artists = []

    frame_sequence = []
    for left, right in zip(steps, steps[1:]):
        frame_sequence.extend(
            (left, right, frame / (frames_between + 1))
            for frame in range(frames_between + 1)
        )
    frame_sequence.append((steps[-1], steps[-1], 0.0))

    def update(frame):
        for artist in dynamic_artists:
            artist.remove()
        dynamic_artists.clear()
        left, right, fraction = frame_sequence[frame]
        frame_time = times[left] + (times[right] - times[left]) * fraction
        ax.set_title(f"Network received signal strength — t = {frame_time:g} s")
        current_satcom = satcom.get(left) if satcom is not None else None
        if current_satcom is not None:
            status = "AVAILABLE" if current_satcom["available"] else "UNAVAILABLE"
            satcom_text = (
                f"SATCOM · KA / AMOS-4\n"
                f"{status} at step {left}\n"
                f"Elevation  {current_satcom['elevation_deg']:.1f} deg\n"
                f"Range      {current_satcom['range_km']:.0f} km\n"
                f"Status     {current_satcom['reason']}\n\n"
            )
        elif satcom is None:
            satcom_text = "SATCOM · KA / AMOS-4\nUnavailable (no satcom.csv)\n\n"
        else:
            satcom_text = f"SATCOM · KA / AMOS-4\nNo data for step {left}\n\n"
        text = metrics_text.split("SATCOM · KA / AMOS-4\n", 1)[0] + satcom_text
        metrics_artist.set_text(text + "Latency and throughput are reported\n"
                                "by traffic class, not radio band.\n"
                                "ETX is grouped by link band.")

        interpolated_nodes = {
            node: tuple(
                nodes[left][node][axis] * (1.0 - fraction)
                + nodes[right][node][axis] * fraction
                for axis in range(3)
            )
            for node in node_ids
        }
        left_links = {
            (int(link["i"]), int(link["j"]), str(link["band"])): link
            for link in links.get(left, [])
        }
        right_links = {
            (int(link["i"]), int(link["j"]), str(link["band"])): link
            for link in links.get(right, [])
        }
        for key in left_links.keys() | right_links.keys():
            left_link, right_link = left_links.get(key), right_links.get(key)
            i, j, band = key
            x1, y1, _ = interpolated_nodes[i]
            x2, y2, _ = interpolated_nodes[j]
            if left_link and right_link:
                rx_dbm = (float(left_link["rx_dbm"]) * (1.0 - fraction)
                          + float(right_link["rx_dbm"]) * fraction)
                alpha = 0.9
            elif left_link:
                rx_dbm = float(left_link["rx_dbm"])
                alpha = 0.9 * (1.0 - fraction)
            else:
                rx_dbm = float(right_link["rx_dbm"])
                alpha = 0.9 * fraction
            # Opposing curves keep simultaneous L- and Ku-band links visible.
            curve = 0.12 if band == "L" else -0.12
            patch = FancyArrowPatch(
                (x1, y1),
                (x2, y2),
                arrowstyle="-",
                connectionstyle=f"arc3,rad={curve}",
                linewidth=2.4,
                linestyle="-" if band == "L" else "--",
                color=cmap(norm(rx_dbm)),
                alpha=alpha,
                zorder=1,
            )
            ax.add_patch(patch)
            dynamic_artists.append(patch)

        ship_positions = [interpolated_nodes[node] for node in node_ids if node != uav_node]
        if ship_positions:
            dynamic_artists.append(ax.scatter(
                [p[0] for p in ship_positions],
                [p[1] for p in ship_positions],
                s=85,
                marker="o",
                color="#3569a8",
                edgecolors="white",
                linewidths=0.8,
                zorder=3,
            ))
        uav_x, uav_y, _ = interpolated_nodes[uav_node]
        dynamic_artists.append(ax.scatter([uav_x], [uav_y], s=180, marker="*",
                                          color="#e87522", edgecolors="white",
                                          linewidths=0.8, zorder=4))

        for node in node_ids:
            x, y, _ = interpolated_nodes[node]
            dynamic_artists.append(
                ax.annotate(str(node), (x, y), xytext=(5, 5), textcoords="offset points",
                            fontsize=8, zorder=5)
            )

    animation = FuncAnimation(
        fig, update, frames=range(len(frame_sequence)), interval=1000 / fps, repeat=True
    )
    if output_path.suffix.lower() != ".gif":
        raise ValueError("this renderer writes GIF files; choose an output path ending in .gif")
    try:
        animation.save(output_path, writer=PillowWriter(fps=fps), dpi=dpi)
    finally:
        plt.close(fig)


def main() -> None:
    default_output = Path(__file__).resolve().parent / "network_signal_strength.gif"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nodes", type=Path, required=True, help="scenario nodes.csv")
    parser.add_argument("--linkbudget", type=Path, required=True,
                        help="ns-3 *_linkbudget.csv with per-step rx_dbm values")
    parser.add_argument("--latency", type=Path, default=None,
                        help="*_latency.csv (default: inferred next to --linkbudget)")
    parser.add_argument("--lthroughput", type=Path, default=None,
                        help="*_lthroughput.csv (default: inferred next to --linkbudget)")
    parser.add_argument("--datatransfer", type=Path, default=None,
                        help="*_datatransfer.csv (default: inferred next to --linkbudget)")
    parser.add_argument("--linketx", type=Path, default=None,
                        help="*_linketx.csv (default: inferred next to --linkbudget)")
    parser.add_argument("--nodes-lla", type=Path, default=None,
                        help="geographic node positions CSV (default: nodes_lla.csv next to --nodes)")
    parser.add_argument("--satcom", type=Path, default=None,
                        help="SATCOM availability CSV (default: satcom.csv next to --nodes)")
    default_dem = Path(__file__).resolve().parents[1] / "output_hh.tif"
    parser.add_argument("--dem", type=Path, default=default_dem if default_dem.exists() else None,
                        help="georeferenced DEM raster (default: repository output_hh.tif, if present)")
    parser.add_argument("--output", type=Path, default=default_output,
                        help=f"output GIF (default: {default_output})")
    parser.add_argument("--fps", type=float, default=12.0, help="playback frames per second")
    parser.add_argument("--frames-between", type=int, default=5,
                        help="interpolated frames between scenario snapshots (default: 5)")
    parser.add_argument("--dpi", type=int, default=120, help="output resolution")
    args = parser.parse_args()
    if not math.isfinite(args.fps) or args.fps <= 0:
        parser.error("--fps must be a positive finite number")
    if args.dpi <= 0:
        parser.error("--dpi must be a positive integer")
    if args.frames_between < 0:
        parser.error("--frames-between must be non-negative")
    try:
        render(args.nodes, args.linkbudget, args.output, args.fps, args.dpi, args.frames_between,
               args.latency, args.lthroughput, args.datatransfer, args.linketx,
               args.nodes_lla or args.nodes.with_name("nodes_lla.csv"), args.dem,
               args.satcom or args.nodes.with_name("satcom.csv"))
    except ValueError as exc:
        parser.error(str(exc))
    print(f"Saved network animation: {args.output.resolve()}")


if __name__ == "__main__":
    main()
