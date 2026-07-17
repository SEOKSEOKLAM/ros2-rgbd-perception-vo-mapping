#!/usr/bin/env python3
import csv
import pathlib
import sys


path = pathlib.Path(sys.argv[1])
rows = list(csv.DictReader(path.open()))
output = path.with_name("benchmark_summary.md")
columns = [
    "scene", "warmup_frame_count", "measured_frame_count", "source_publish_rate_hz",
    "output_rate_hz", "processing_throughput_estimate_hz", "projection_mean_ms",
    "filtering_mean_ms", "segmentation_mean_ms", "clustering_mean_ms",
    "end_to_end_mean_ms", "end_to_end_p95_ms", "raw_point_count_mean",
    "filtered_point_count_mean", "non_plane_point_count_mean",
    "detected_obstacle_count", "precision", "recall", "centroid_rmse_m"]
lines = [
    "# V2 Benchmark Summary", "",
    "All rows use one global perception configuration and deterministic synthetic RGB-D. "
    "Source rate, subscriber-observed output rate, serial C++ processing throughput estimate, "
    "and end-to-end latency are intentionally reported as different quantities.", "",
    "|" + "|".join(columns) + "|",
    "|" + "|".join(["---"] * len(columns)) + "|",
]
lines += ["|" + "|".join(row[column] for column in columns) + "|" for row in rows]
output.write_text("\n".join(lines) + "\n")

try:
    import matplotlib.pyplot as plt
    scenes = [row["scene"] for row in rows]
    stages = ["projection", "filtering", "segmentation", "clustering"]
    x = list(range(len(scenes)))
    width = 0.18
    for index, stage in enumerate(stages):
        values = [float(row[f"{stage}_mean_ms"]) for row in rows]
        plt.bar([value + (index - 1.5) * width for value in x], values, width=width, label=stage)
    plt.xticks(x, scenes, rotation=15)
    plt.ylabel("Mean C++ stage latency (ms)")
    plt.legend()
    plt.tight_layout()
    plt.savefig(path.with_name("latency_plot.png"))
    plt.close()
    precision = [float(row["precision"]) for row in rows]
    recall = [float(row["recall"]) for row in rows]
    plt.bar([value - 0.2 for value in x], precision, width=0.4, label="precision")
    plt.bar([value + 0.2 for value in x], recall, width=0.4, label="recall")
    plt.xticks(x, scenes, rotation=15)
    plt.ylim(0, 1.05)
    plt.legend()
    plt.tight_layout()
    plt.savefig(path.with_name("detection_metrics.png"))
    plt.close()
except Exception as error:
    print("Plot generation PARTIAL:", error)
