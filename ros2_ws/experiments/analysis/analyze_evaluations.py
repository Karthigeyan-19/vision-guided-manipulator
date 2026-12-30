#!/usr/bin/env python3
"""Analyze the two evaluation CSVs; never impute missing measurements.

Usage:
    python3 analyze_evaluations.py
    python3 analyze_evaluations.py --baseline /path/to/seed42.csv \
        --improved /path/to/seed43.csv --output /path/to/plots
"""
import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator

ROOT = Path(__file__).resolve().parent
COLORS = ["#4877A8", "#087E82"]
ORANGE = "#C77B22"
RED = "#A74646"
INK = "#182B3B"
MUTED = "#566675"
GRID = "#DFE6EB"
TARGET = np.array([0.50, 0.15, 0.27])
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 13,
    "axes.labelsize": 13, "axes.titlesize": 16,
    "axes.labelcolor": INK, "text.color": INK,
    "xtick.color": MUTED, "ytick.color": MUTED,
    "axes.edgecolor": GRID, "axes.spines.top": False,
    "axes.spines.right": False, "axes.axisbelow": True,
    "grid.color": GRID, "grid.linewidth": 0.8,
    "legend.fontsize": 11, "legend.frameon": False,
    "figure.facecolor": "white", "savefig.facecolor": "white",
    "figure.dpi": 120, "savefig.dpi": 220,
})


def load(path):
    d = pd.read_csv(path).sort_values("trial").reset_index(drop=True)
    needed = {"trial", "success", "status", "controller_exit_code",
              "localization_error_mm", "localization_pass", "placement_error_mm",
              "lift_mm", "execution_time_s"}
    needed |= {f"{stem}_{axis}" for stem in ["start", "estimated", "final"]
               for axis in "xyz"}
    missing = needed - set(d.columns)
    if missing:
        raise ValueError(f"{path}: Missing fields: {sorted(missing)}")
    if d.trial.duplicated().any() or not d.success.isin([0, 1]).all():
        raise ValueError(f"{path}: Duplicate trial or invalid success flag")
    return d


def stats(series):
    a = pd.to_numeric(series, errors="raise").dropna().to_numpy(float)
    return dict(n=len(a), mean=a.mean(), sd=a.std(ddof=1) if len(a)>1 else np.nan,
                max=a.max(), min=a.min(), rmse=np.sqrt(np.mean(a*a))) if len(a) else {
                    k: np.nan for k in ("mean", "sd", "max", "min", "rmse")
                } | {"n": 0}


def groups(d):
    """Classify observed end-to-end outcomes, not guessed physical outcomes."""
    ran = (d.controller_attempted.eq(1) if "controller_attempted" in d.columns
           else d.controller_exit_code.notna())
    return (int(d.success.eq(1).sum()),
            int((d.success.eq(0) & ~ran).sum()),
            int((d.success.eq(0) & ran).sum()))


def make_fig(title, subtitle, size=(11.4, 5.0)):
    fig, ax = plt.subplots(figsize=size)
    fig.text(.075, .955, title, fontweight="bold", fontsize=20, va="top")
    fig.text(.075, .875, subtitle, fontsize=11.5, color=MUTED, va="top")
    fig.subplots_adjust(left=.105, right=.96, bottom=.17, top=.76)
    return fig, ax


def finish(fig, path):
    fig.savefig(path, dpi=220)
    plt.close(fig)


def trial_plot(runs, labels, key, title, subtitle, ylabel, path, ylim=None,
               highlight=None, refline=None):
    fig, ax = make_fig(title, subtitle)
    for i, (d, label) in enumerate(zip(runs, labels)):
        ok = d[key].notna()
        ax.plot(d.trial, d[key], "-", color=COLORS[i], lw=1.4, alpha=.70)
        ax.scatter(d.loc[ok & d.success.eq(1), "trial"],
                   d.loc[ok & d.success.eq(1), key],
                   color=COLORS[i], s=39, label=label, zorder=3)
        incomplete = ok & d.success.eq(0)
        if incomplete.any():
            ax.scatter(d.loc[incomplete, "trial"], d.loc[incomplete, key],
                       facecolor="white", edgecolor=ORANGE, linewidth=2,
                       s=95, marker="D", label="Final placement unverified", zorder=5)
        if key in ("localization_error_mm", "placement_error_mm", "lift_mm"):
            mean = d[key].mean()
            ax.axhline(mean, linestyle=":", color=COLORS[i], lw=1, alpha=.75)
    if refline:
        y, label = refline
        ax.axhline(y, ls="--", color=RED, lw=1.6, label=label)
    if highlight:
        x, y, label, offset = highlight
        ax.annotate(label, (x,y), xytext=offset, textcoords="offset points",
                    color=INK, fontsize=11, arrowprops={"arrowstyle":"-", "color":MUTED})
    ax.set(xlabel="Trial number (within each evaluation)", ylabel=ylabel)
    ax.set_xlim(.4, max(d.trial.max() for d in runs)+.7)
    if ylim: ax.set_ylim(*ylim)
    ax.xaxis.set_major_locator(MaxNLocator(integer=True, nbins=12))
    ax.grid(axis="y")
    ax.legend(loc="upper right", ncol=2, fontsize=10)
    finish(fig, path)


def outcomes(runs, labels, out):
    fig, ax = make_fig("End-to-end outcome by evaluation",
                       "Verified transfers only count as success; unresolved trials remain in the denominator.")
    counts = np.array([groups(d) for d in runs])
    total = counts.sum(axis=1)
    left = np.zeros(2)
    for i, (color, name) in enumerate(zip([COLORS[1], RED, ORANGE],
                ["Verified success", "Not run: setup failure", "Run: final outcome unverified"])):
        vals = counts[:,i] / total * 100
        bars = ax.barh(labels, vals, left=left, height=.52, color=color, label=name)
        for j, (v, b) in enumerate(zip(vals, bars)):
            if counts[j,i]:
                ax.text(left[j]+v/2, b.get_y()+b.get_height()/2,
                        f"{counts[j,i]}" if i else f"{counts[j,i]}/{total[j]}  |  {v:.2f}%",
                        ha="center", va="center", color="white", fontweight="bold",
                        fontsize=12 if i==0 else 10)
        left += vals
    ax.invert_yaxis()
    ax.set_xlim(0,100)
    ax.set_xticks(np.arange(0,101,20), [f"{x}%" for x in np.arange(0,101,20)])
    ax.set_xlabel("Share of all attempted trials")
    ax.legend(loc="upper center", bbox_to_anchor=(.5,-.22), ncol=3, fontsize=10)
    fig.subplots_adjust(left=.20, bottom=.29, top=.75, right=.96)
    ax.spines["left"].set_visible(False)
    finish(fig, out/"01_outcomes.png")


def spatial(runs, labels, out):
    fig = plt.figure(figsize=(11.4,5.4))
    fig.text(.075,.955,"Workspace coverage and final placement", fontsize=20,
             fontweight="bold",va="top")
    fig.text(.075,.875,"Top view in robot-base coordinates; right panel magnifies the placement error.",
             color=MUTED,fontsize=11.5,va="top")
    left,right = fig.subplots(1,2)
    fig.subplots_adjust(left=.105,right=.96,bottom=.19,top=.75,wspace=.33)
    for i,(d,label) in enumerate(zip(runs,labels)):
        ok=d.start_x.notna()&d.success.eq(1)
        left.scatter(d.loc[ok,"start_x"],d.loc[ok,"start_y"],s=39,
                     c=COLORS[i],label=label,alpha=.85)
        missed=d.start_x.notna()&d.success.eq(0)
        if missed.any():
            left.scatter(d.loc[missed,"start_x"],d.loc[missed,"start_y"],s=95,
                         marker="D",facecolor="white",edgecolor=ORANGE,linewidth=2,
                         label="Final pose unverified")
        ok=d.final_x.notna() & d.final_y.notna() & d.success.eq(1)
        right.scatter((d.loc[ok,"final_x"]-TARGET[0])*1000,
                      (d.loc[ok,"final_y"]-TARGET[1])*1000,
                      c=COLORS[i],s=40,label=label,alpha=.85)
    left.scatter([TARGET[0]],[TARGET[1]],marker="*",s=180,color=INK,
                  label="Placement target",zorder=4)
    left.set(xlabel="Base X (m)",ylabel="Base Y (m)",title="Initial cube positions")
    left.set_xlim(.40,.59); left.set_ylim(-.24,.19)
    left.legend(fontsize=9,loc="upper right")
    right.scatter([0],[0],marker="*",s=170,color=INK,label="Target",zorder=4)
    right.axvline(0,color=MUTED,lw=1,ls=":"); right.axhline(0,color=MUTED,lw=1,ls=":")
    right.set(xlabel="Final X minus target (mm)",ylabel="Final Y minus target (mm)",
              title="Verified final positions")
    right.set_xlim(-1.55,.18); right.set_ylim(-.2,.15)
    right.legend(fontsize=9,loc="lower right")
    for ax in (left,right): ax.grid()
    finish(fig,out/"05_workspace_and_placement.png")


def biases(runs, labels, out):
    fig, axes=plt.subplots(1,2,figsize=(11.4,5.0))
    fig.text(.075,.955,"Signed coordinate errors",fontsize=20,fontweight="bold",va="top")
    fig.text(.075,.875,"Mean error with sample standard deviation; zero is the ideal value.",
             color=MUTED,fontsize=11.5,va="top")
    fig.subplots_adjust(left=.10,right=.96,bottom=.20,top=.75,wspace=.30)
    xx=np.arange(3); width=.29
    for i,(d,label) in enumerate(zip(runs,labels)):
        est=d[[f"estimated_{a}" for a in "xyz"]].to_numpy(float)
        start=d[[f"start_{a}" for a in "xyz"]].to_numpy(float)
        final=d.loc[d.success.eq(1),[f"final_{a}" for a in "xyz"]].to_numpy(float)
        for ax,arr in zip(axes,[(est-start)*1000,(final-TARGET)*1000]):
            ax.bar(xx+(i-.5)*width,np.nanmean(arr,axis=0),width=width*.9,
                   yerr=np.nanstd(arr,axis=0,ddof=1),label=label,color=COLORS[i],
                   capsize=4,error_kw={"elinewidth":1.1,"ecolor":INK})
    for ax,title in zip(axes,["Localization: estimated - start","Placement: final - target"]):
        ax.axhline(0,lw=1,color=INK)
        ax.set_xticks(xx,["X","Y","Z"])
        ax.set_ylabel("Signed error (mm)")
        ax.set_title(title,fontsize=13.5)
        ax.set_ylim(-1.5,1.7)
        ax.grid(axis="y")
    axes[0].legend(loc="lower left",fontsize=10)
    finish(fig,out/"06_coordinate_bias.png")


def distributions(runs,labels,out):
    fig,axes=plt.subplots(1,2,figsize=(11.4,5))
    fig.text(.075,.955,"Localization and placement error distributions",
             fontsize=20,fontweight="bold",va="top")
    fig.text(.075,.875,"Each dot is one measured trial; boxes show the median and middle 50%.",
             color=MUTED,fontsize=11.5,va="top")
    fig.subplots_adjust(left=.10,right=.96,bottom=.20,top=.76,wspace=.30)
    rng=np.random.default_rng(42)
    for ax,key,title in zip(axes,["localization_error_mm","placement_error_mm"],
                             ["Localization","Placement"]):
        for i,(d,label) in enumerate(zip(runs,labels)):
            a=d[key].dropna().to_numpy()
            bp=ax.boxplot([a],positions=[i+1],widths=.32,patch_artist=True,
                         showfliers=False,medianprops={"color":INK,"linewidth":2})
            bp["boxes"][0].set_facecolor(COLORS[i]);bp["boxes"][0].set_alpha(.20)
            ax.scatter(i+1+rng.uniform(-.105,.105,len(a)),a,color=COLORS[i],
                       s=27,alpha=.75,zorder=4)
        ax.set_xticks([1,2],[f"Seed 42\n(n={runs[0][key].count()})",
                              f"Seed 43\n(n={runs[1][key].count()})"])
        ax.set_title(title)
        ax.set_ylabel("3D error (mm)")
        ax.set_ylim(0,2.12)
        ax.grid(axis="y")
    finish(fig,out/"07_error_distributions.png")


def coordinate_agreement(runs, labels, out):
    fig,axes=plt.subplots(1,2,figsize=(11.4,5.0))
    fig.text(.075,.955,"Camera estimate versus recorded initial position",
             fontsize=20,fontweight="bold",va="top")
    fig.text(.075,.875,"Identity line = perfect estimate. Z is fixed at 0.270 m in these logged trials.",
             color=MUTED,fontsize=11.5,va="top")
    fig.subplots_adjust(left=.10,right=.96,bottom=.19,top=.75,wspace=.34)
    for ax,axis in zip(axes,"xy"):
        mi=min(d[f"start_{axis}"].min() for d in runs)-.01
        ma=max(d[f"estimated_{axis}"].max() for d in runs)+.01
        ax.plot([mi,ma],[mi,ma],color=MUTED,ls="--",lw=1.5,label="Identity")
        for i,(d,label) in enumerate(zip(runs,labels)):
            ax.scatter(d[f"start_{axis}"],d[f"estimated_{axis}"],
                       color=COLORS[i],s=35,alpha=.8,label=label)
        ax.set(xlabel=f"Recorded start {axis.upper()} (m)",
               ylabel=f"Estimated {axis.upper()} (m)",xlim=(mi,ma),ylim=(mi,ma))
        ax.set_aspect("equal",adjustable="box")
        ax.grid()
    axes[0].legend(loc="upper left",fontsize=9.5)
    finish(fig,out/"08_coordinate_agreement.png")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--baseline",type=Path,default=ROOT/"data/evaluation_seed42.csv")
    p.add_argument("--improved",type=Path,default=ROOT/"data/evaluation_seed43.csv")
    p.add_argument("--output",type=Path,default=ROOT/"plots")
    args=p.parse_args()
    out=args.output
    out.mkdir(parents=True,exist_ok=True)
    runs=[load(args.baseline),load(args.improved)]
    labels=["Seed 42 / v1","Seed 43 / v2"]
    loc_count=sum(d.localization_error_mm.count() for d in runs)
    loc_pass=sum(d.localization_error_mm.le(5).sum() for d in runs)
    place_count=sum(d.placement_error_mm.count() for d in runs)
    place_pass=sum(d.placement_error_mm.le(10).sum() for d in runs)
    lift_count=sum(d.lift_mm.count() for d in runs)
    lift_pass=sum(d.lift_mm.ge(100).sum() for d in runs)
    outcomes(runs,labels,out)
    trial_plot(runs,labels,"localization_error_mm","3D localization error by trial",
               f"{loc_pass}/{loc_count} measured estimates within 5 mm. Dotted lines = run means; absent data omitted.",
               "Localization error (mm)",out/"02_localization.png",ylim=(0,2.55))
    trial_plot(runs,labels,"placement_error_mm","3D placement error by trial",
               f"{place_pass}/{place_count} measured placements within 10 mm. Missing final poses are omitted.",
               "Placement error (mm)",out/"03_placement.png",ylim=(0,2.1))
    trial_plot(runs,labels,"execution_time_s","Controller execution time by trial",
               "Wall-clock duration includes controller startup and programmed pauses, not only arm motion.",
               "Execution time (s)",out/"04_execution_time.png",ylim=(19,45),
               highlight=(runs[1].iloc[0].trial,runs[1].iloc[0].execution_time_s,
                          f"First v2 trial: {runs[1].iloc[0].execution_time_s:.2f} s",(28,5)))
    spatial(runs,labels,out)
    biases(runs,labels,out)
    distributions(runs,labels,out)
    coordinate_agreement(runs,labels,out)
    trial_plot(runs,labels,"lift_mm","Measured vertical lift by trial",
               f"{lift_pass}/{lift_count} sampled lifts meet the 100 mm requirement. Peak height is sampled.",
               "Measured lift (mm)",out/"09_lift.png",ylim=(95,138),
               refline=(100,"100 mm criterion"))
    lines=["# Vision-guided pick-and-place: evaluation summary","",
           "Results computed from the supplied trial-level CSVs. No missing values imputed.","",
           "| Metric | Seed 42 / v1 | Seed 43 / v2 |","|---|---:|---:|"]
    lines += [f"| Attempted trials | {len(runs[0])} | {len(runs[1])} |",
              f"| Verified successes | {groups(runs[0])[0]} | {groups(runs[1])[0]} |",
              f"| Verified success rate | {100*runs[0].success.mean():.2f}% | {100*runs[1].success.mean():.2f}% |"]
    for key,label,unit in [("localization_error_mm","Localization","mm"),
                           ("placement_error_mm","Placement","mm"),("lift_mm","Measured lift","mm"),
                           ("execution_time_s","Execution time","s")]:
        s=[stats(d[key]) for d in runs]
        for k,term in [("n","samples"),("mean","mean"),("sd","sample SD"),
                       ("max","maximum"),("rmse","RMS" if key in ("lift_mm","execution_time_s") else "RMSE")]:
            if k=="rmse" and key in ("lift_mm","execution_time_s"): continue
            v=[f"{a[k]:.0f}" if k=="n" else f"{a[k]:.3f} {unit}" for a in s]
            lines.append(f"| {label}, {term} | {v[0]} | {v[1]} |")
    lines += ["","## Recorded unsuccessful trials",""]
    for d,label in zip(runs,labels):
        for _,r in d.loc[d.success.eq(0)].iterrows():
            detail=r.get("setup_detail","")
            lines.append(f"- **{label}, trial {int(r.trial)}:** {str(r.status).strip().replace(chr(10),' ')}. {str(detail).strip()}")
    lines += ["","## Interpretation",
              "- Trial 10 (v1) did not run because cube reset timed out.",
              "- Trial 23 (v2) localized and lifted the cube; controller exit code 0, but final pose query timed out. Final placement remains unverified.",
              "- All results are for one green cube, fixed geometry and placing target, simulated physics, and overhead RGB-D HSV segmentation.",
              "- Logged estimates and initial coordinates are rounded; use the recorded start rather than claiming independent metrology.",
              "- Peak lift is a sampled measurement. Timing is wall-clock duration and includes programmed pauses and startup.",
              "- The configurations differ; the difference in success rates is descriptive, not a controlled causal comparison.",
              "- Seed 43 v2 has 21 first-attempt resets and two second-attempt resets; one verified by pose without an acknowledgement.",
              "- These samples support a portfolio demonstration, not a general guarantee of physical manipulation performance."]
    (out/"evaluation_summary.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
    print(f"Saved {len(list(out.glob('*.png')))} plots and evaluation_summary.md to {out}")

if __name__=="__main__":
    main()
