#!/usr/bin/env python3
"""Render public portfolio charts from accepted metrics; performs no experiment."""
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = json.loads((ROOT / "docs/portfolio_metrics.json").read_text())
OUT = ROOT / "docs/images/portfolio"
OUT.mkdir(parents=True, exist_ok=True)

def finish(name, title):
    plt.title(title + "\nAccepted metrics summary — no new experiment")
    plt.tight_layout(); plt.savefig(OUT / name, dpi=150); plt.close()

p = DATA["perception"]; x = np.arange(len(p["scenarios"])); w = 0.36
plt.figure(figsize=(7, 3.8)); plt.bar(x-w/2, p["precision"], w, label="Precision"); plt.bar(x+w/2, p["recall"], w, label="Recall")
plt.xticks(x, ["single", "multi", "noisy", "occlusion"]); plt.ylim(0, 1.08); plt.legend(); finish("perception_metrics.png", "Deterministic synthetic RGB-D perception")

v = DATA["visual_odometry"]; plt.figure(figsize=(5.5, 3.8)); plt.bar(v["sequences"], v["ate_rmse_m"], color=["#2471A3", "#5DADE2"]); plt.ylabel("ATE RMSE (m), fixed-scale SE(3)"); finish("vo_ate.png", "TUM RGB-D visual odometry")

m = DATA["mapping"]; x=np.arange(2); plt.figure(figsize=(6, 3.8)); plt.bar(x-w/2,m["estimated_fscore_0_10m"],w,label="Estimated VO map"); plt.bar(x+w/2,m["no_motion_fscore_0_10m"],w,label="No-motion baseline"); plt.xticks(x,m["sequences"]); plt.ylim(0,1); plt.ylabel("F-score @ 0.10 m"); plt.legend(); finish("mapping_fscore.png", "VO-guided map consistency")

plt.figure(figsize=(5.5,3.8)); plt.bar(m["sequences"],m["symmetric_p95_m"],color=["#229954","#52BE80"]); plt.ylabel("Symmetric NN p95 (m)"); finish("mapping_p95.png", "Post-hoc GT-oracle reference evaluation")
