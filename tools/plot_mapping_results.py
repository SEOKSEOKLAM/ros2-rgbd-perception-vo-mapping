#!/usr/bin/env python3
"""Create deterministic offline evidence plots for VO-guided mapping."""
import argparse, csv, json, struct
from pathlib import Path
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

def pcd(path):
    lines=Path(path).read_text().splitlines(); start=next(i for i,x in enumerate(lines) if x.startswith("DATA "))+1
    data=np.loadtxt(lines[start:], ndmin=2); return data[:,:3]
def traj(path):
    a=np.loadtxt(path, comments="#", ndmin=2); return a[:,0],a[:,1:4]
def alignment(est_path, gt_path):
    te,e=traj(est_path); tg,g=traj(gt_path); pairs=[]
    for i,t in enumerate(te):
        j=np.argmin(abs(tg-t))
        if abs(tg[j]-t)<=.02: pairs.append((i,j))
    e=e[[i for i,j in pairs]]; g=g[[j for i,j in pairs]]; ec=e.mean(0); gc=g.mean(0)
    u,_,vt=np.linalg.svd((e-ec).T@(g-gc)); r=vt.T@u.T
    if np.linalg.det(r)<0: vt[-1]*=-1; r=vt.T@u.T
    return r,gc-r@ec
def sample(x,n=25000): return x[np.linspace(0,len(x)-1,min(n,len(x)),dtype=int)]
def save(fig,out,title): fig.suptitle("Offline visualization | "+title); fig.tight_layout(); fig.savefig(out,dpi=150); plt.close(fig)
def main():
    a=argparse.ArgumentParser(); a.add_argument("--result",required=True); a.add_argument("--sequence",required=True); a.add_argument("--estimated-trajectory",required=True); a.add_argument("--groundtruth",required=True); args=a.parse_args()
    root=Path(args.result); out=root/"plots"; out.mkdir(exist_ok=True)
    est,ref,base=pcd(root/"estimated_vo_map.pcd"),pcd(root/"gt_oracle_map.pcd"),pcd(root/"no_motion_map.pcd")
    r,t=alignment(args.estimated_trajectory,args.groundtruth); est=est@r.T+t; base=base@r.T+t
    title=f"{args.sequence} | voxel 0.04 m"
    for name,cloud,label in [("estimated_map_3d",est,"estimated"),("reference_map_3d",ref,"GT oracle/reference"),("no_motion_map_3d",base,"no-motion baseline")]:
        q=sample(cloud); fig=plt.figure(); ax=fig.add_subplot(projection="3d"); ax.scatter(q[:,0],q[:,1],q[:,2],s=.2); ax.set_title(f"{label} | shown {len(q)}/{len(cloud)} points"); save(fig,out/f"{name}.png",title)
    for name,axes in [("overlay_xy",(0,1)),("overlay_xz",(0,2))]:
        fig,ax=plt.subplots(); x,y=sample(est),sample(ref); ax.scatter(y[:,axes[0]],y[:,axes[1]],s=.2,label="reference"); ax.scatter(x[:,axes[0]],x[:,axes[1]],s=.2,label="estimated",alpha=.5); ax.legend(); save(fig,out/f"{name}.png",title)
    fig,ax=plt.subplots(); x,y=sample(est),sample(ref); ax.scatter(y[:,0],y[:,1],s=.2,label="reference"); ax.scatter(x[:,0],x[:,1],s=.2,label="estimated",alpha=.5); ax.set_aspect("equal"); ax.legend(); save(fig,out/"top_down_xy.png",title)
    rows=list(csv.DictReader(open(root/"frame_metrics.csv"))); k=[x for x in rows if x["keyframe"]=="1"]
    for name,key,ylabel in [("map_growth","total_map_voxels","voxels"),("mapping_latency","total_mapping_ms","ms"),("memory_growth","process_rss_kb","RSS kB")]:
        fig,ax=plt.subplots(); ax.plot([int(x["frame_index"]) for x in k],[float(x[key]) for x in k]); ax.set_xlabel("frame"); ax.set_ylabel(ylabel); save(fig,out/f"{name}.png",title)
    d=np.r_[cKDTree(ref).query(est)[0],cKDTree(est).query(ref)[0]]; fig,ax=plt.subplots(); ax.hist(d,bins=60); ax.set_xlabel("symmetric nearest distance (m)"); save(fig,out/"nearest_error_distribution.png",title)
    metrics=json.load(open(root/"map_consistency_metrics.json")); fs=metrics["estimated_vo_map"]["threshold_metrics"]; fig,ax=plt.subplots(); ax.plot([x["threshold_m"] for x in fs],[x["fscore"] for x in fs],marker="o"); ax.set_ylim(0,1); ax.set_xlabel("threshold (m)"); ax.set_ylabel("F-score"); save(fig,out/"fscore_thresholds.png",title)
    (root/"plot_manifest.json").write_text(json.dumps({"offline":True,"sequence":args.sequence,"map_voxel_m":.04,"estimated_points":len(est),"reference_points":len(ref),"deterministic_display_cap":25000,"plots":sorted(p.name for p in out.glob("*.png"))},indent=2)+"\n")
if __name__=="__main__": main()
