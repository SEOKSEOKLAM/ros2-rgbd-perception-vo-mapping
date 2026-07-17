#!/usr/bin/python3
import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("metrics")
    parser.add_argument("output")
    args = parser.parse_args()
    with Path(args.metrics).open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    stages = ["extraction_latency_ms", "matching_latency_ms", "depth_build_latency_ms",
              "pnp_latency_ms", "total_latency_ms"]
    summary = {"frame_count": len(rows), "latency_ms": {},
               "tracking_states": Counter(row["tracking_state"] for row in rows),
               "failure_reasons": Counter(row["failure_reason"] for row in rows if row["failure_reason"])}
    for stage in stages:
        values = np.asarray([float(row[stage]) for row in rows])
        summary["latency_ms"][stage.removesuffix("_latency_ms")] = {
            "mean": float(values.mean()), "p50": float(np.percentile(values, 50)),
            "p95": float(np.percentile(values, 95))}
    summary["tracking_states"] = dict(summary["tracking_states"])
    summary["failure_reasons"] = dict(summary["failure_reasons"])
    Path(args.output).write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
