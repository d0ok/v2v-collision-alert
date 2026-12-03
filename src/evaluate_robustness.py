"""Etape 8 : (1) balayage du seuil EEBL ; (2) S4 delai des messages ; (3) S5 pertes de messages.

Rejoue les journaux de l'etape 7 (results/s7) : aucun nouveau run SUMO.
Le canal A (capteur local) ne depend ni du delai ni des pertes : il sert de reference fixe.
Memes seuils et memes graines de bruit pour A et B. Detecteur affiche : TTC+EEBL (le CSV a aussi TTC seul).
Sorties : tableaux imprimes, results/s8_robustness.csv, results/s8_eebl_sweep.png, results/s8_robustness.png
"""
import copy
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml
from scipy import stats

sys.path.insert(0, str(Path(__file__).parent))
import eval_lib as E
from eval_lib import fmt
from channels import local_sensor, v2v_receiver

ROOT = Path(__file__).resolve().parents[1]
cfg = yaml.safe_load((ROOT / "config" / "default.yaml").read_text(encoding="utf-8"))
N, rb = cfg["evaluation"]["n_seeds"], cfg["robustness"]
OUT = ROOT / "results" / "s7"
SCN = ["S1", "S2", "S3", "S3b"]
DET = {"TTC": False, "TTC+EEBL": True}
EEBL0, DELAY0 = cfg["risk"]["eebl_decel"], cfg["v2v"]["delay"]
params = pd.read_csv(OUT / "params.csv")

# ---- chargement des runs, episodes (verite terrain) et canal A (une seule fois) ----
runs = []
for scn in SCN:
    for k in range(N):
        prm = params[(params.scenario == scn) & (params.k == k)].iloc[0]
        names = prm["order"].split(",")
        df = pd.read_csv(OUT / f"{scn}_k{k:02d}.csv")
        run = dict(scn=scn, k=k, df=df, names=names, ego=names[-1], t=df["t"].to_numpy(),
                   ego_v=df[f"{names[-1]}_v"].to_numpy(), eps=E.find_episodes(df, names, cfg),
                   t_react=prm["t_ego_brake"], seed=cfg["seed"] + k)       # MEME graine pour A et B
        run["A"] = E.prepare([local_sensor(df, cfg, np.random.default_rng(run["seed"]),
                                           target=names[-2], ego=run["ego"])], run["ego_v"], cfg)
        runs.append(run)




def channel_B(run, delay, loss):
    c = copy.deepcopy(cfg)
    c["v2v"]["delay"], c["v2v"]["loss_rate"] = delay, loss

    targets = run["names"][:-1]

    # Independent, reproducible streams for each target:
    # one stream for packet loss, another for measurement noise.
    target_seeds = np.random.SeedSequence(run["seed"]).spawn(len(targets))

    per = []

    for target, target_seed in zip(targets, target_seeds):
        loss_seed, noise_seed = target_seed.spawn(2)

        per.append(
            v2v_receiver(
                run["df"],
                c,
                loss_rng=np.random.default_rng(loss_seed),
                noise_rng=np.random.default_rng(noise_seed),
                target=target,
                ego=run["ego"]
            )
        )

    return E.prepare(per, run["ego_v"], cfg)


records = []


def add(study, param, chan, run, series, det, eebl_thr):
    ttc, brake = series
    al = E.alert_times(run["t"], ttc, brake, DET[det], eebl_thr, cfg)
    records.append(dict(study=study, param=param, chan=chan, det=det, scn=run["scn"], k=run["k"],
                        **E.score(al, run["eps"], run["t_react"], cfg)))


# (1) balayage EEBL (A et B au delai/perte de base)
for run in runs:
    B0 = channel_B(run, DELAY0, cfg["v2v"]["loss_rate"])
    for thr in rb["eebl_decels"]:
        add("eebl", thr, "A", run, run["A"], "TTC+EEBL", thr)
        add("eebl", thr, "B", run, B0, "TTC+EEBL", thr)
    for det in DET:                                       # reference A pour S4/S5
        add("ref", np.nan, "A", run, run["A"], det, EEBL0)

# (2) S4 delai (perte 0) et (3) S5 perte (delai de base)
for run in runs:
    for d in rb["delays"]:
        S = channel_B(run, d, 0.0)
        for det in DET:
            add("delay", d, "B", run, S, det, EEBL0)
    for lo in rb["loss_rates"]:
        S = channel_B(run, DELAY0, lo)
        for det in DET:
            add("loss", lo, "B", run, S, det, EEBL0)

rec = pd.DataFrame(records)
rows = []
for key, sub in rec.groupby(["study", "param", "chan", "det", "scn"], dropna=False):
    rows.append(dict(zip(["study", "param", "chan", "det", "scn"], key), **E.agg(sub)))
res = pd.DataFrame(rows)
(ROOT / "results").mkdir(exist_ok=True)
res.to_csv(ROOT / "results" / "s8_robustness.csv", index=False)


def get(study, param, chan, det, scn):
    m = (res.study == study) & (res.chan == chan) & (res.det == det) & (res.scn == scn)
    m &= res.param.isna() if np.isnan(param) else np.isclose(res.param.fillna(-9), param)
    return res[m].iloc[0]


def rc(x):
    return f"{x.detected}/{x.episodes}" if x.episodes else "n/a"


# ================= (1) balayage EEBL =================
print(f"=== (1) Balayage du seuil EEBL (detecteur TTC+EEBL, alerte TTC {cfg['risk']['ttc_alert']} s, {N} graines) ===")
print("Compromis : fausses alertes en circulation normale (S1) contre marge gagnee sur S3 et S3b.")
print("Marge = instant de freinage du conducteur ego - premiere alerte (> 0 = avant le conducteur).\n")
print(f"{'EEBL (m/s2)':>11s} | {'S1 fausses':>10s} | {'S3 rappel':>9s} {'S3 fausses':>10s} {'S3 marge':>9s} | "
      f"{'S3b rappel':>10s} {'S3b fausses':>11s} {'S3b marge':>10s}")
for ch in ("A", "B"):
    print(f"--- canal {ch} ---")
    for thr in rb["eebl_decels"]:
        s1, s3, s3b = (get("eebl", thr, ch, "TTC+EEBL", s) for s in ("S1", "S3", "S3b"))
        mark = " <- actuel" if abs(thr - EEBL0) < 1e-9 else ""
        print(f"{thr:11.1f} | {s1.false_alerts:10d} | {rc(s3):>9s} {s3.false_alerts:10d} {fmt(s3.margin_mean, '+.2f'):>9s} | "
              f"{rc(s3b):>10s} {s3b.false_alerts:11d} {fmt(s3b.margin_mean, '+.2f'):>10s}{mark}")
print()

# ================= (2)(3) S4 delai et S5 pertes =================
def wilcoxon_vs_A(study, param, scn, det="TTC+EEBL"):
    a = rec[(rec.study == "ref") & (rec.det == det) & (rec.scn == scn)].set_index("k").antic
    m = (rec.study == study) & (rec.det == det) & (rec.scn == scn) & np.isclose(rec.param.fillna(-9), param)
    b = rec[m].set_index("k").antic
    both = pd.concat([a, b], axis=1, keys=["A", "B"]).dropna()
    if len(both) < 5:
        return np.nan, np.nan, len(both)
    try:
        p = stats.wilcoxon(both.B, both.A).pvalue
    except ValueError:
        p = np.nan
    return float((both.B - both.A).mean()), p, len(both)


def table(study, title, label, values):
    print(title)
    print("B - A > 0 : V2V alerte plus tot que le capteur local (reference A fixe, meme detecteur TTC+EEBL).\n")
    for scn in SCN:
        a = get("ref", np.nan, "A", "TTC+EEBL", scn)
        print(f"--- {scn} ---")
        print(f"{label:>10s} {'Rappel':>8s} {'Fausses':>8s} {'Anticipation [IC95]':>22s} {'Marge [IC95]':>18s} {'B-A antic.':>11s} {'p':>8s}")
        ant = f"{fmt(a.antic_mean, '+.2f')} [{fmt(a.antic_ci, '.2f')}]"
        mar = f"{fmt(a.margin_mean, '+.2f')} [{fmt(a.margin_ci, '.2f')}]"
        print(f"{'A (ref)':>10s} {rc(a):>8s} {a.false_alerts:8d} {ant:>22s} {mar:>18s} {'':>11s} {'':>8s}")
        for v in values:
            b = get(study, v, "B", "TTC+EEBL", scn)
            d, p, n = wilcoxon_vs_A(study, v, scn)
            ant = f"{fmt(b.antic_mean, '+.2f')} [{fmt(b.antic_ci, '.2f')}]"
            mar = f"{fmt(b.margin_mean, '+.2f')} [{fmt(b.margin_ci, '.2f')}]"
            ptxt = "n/a" if np.isnan(p) else ("<1e-4" if p < 1e-4 else f"{p:.4f}")
            dtxt = "n/a" if np.isnan(d) else f"{d:+.2f}"
            print(f"{v:10.2f} {rc(b):>8s} {b.false_alerts:8d} {ant:>22s} {mar:>18s} {dtxt:>11s} {ptxt:>8s}")
        print()


table("delay", f"=== (2) S4 : delai de transmission (perte = 0 %, {N} graines) ===", "delai (s)", rb["delays"])
table("loss", f"=== (3) S5 : pertes de messages (delai = {DELAY0} s, {N} graines) ===", "perte", rb["loss_rates"])
print("Les lignes 'delai 0.1' (S4) et le seuil EEBL 4.0 (1) doivent reproduire les resultats de l'etape 7.")

# ================= figures =================
fig, ax = plt.subplots(1, 2, figsize=(11, 4))
x = rb["eebl_decels"]
for ch, c in (("A", "tab:blue"), ("B", "tab:orange")):
    ax[0].plot(x, [get("eebl", v, ch, "TTC+EEBL", "S1").false_alerts for v in x], "o-", c=c, label=f"{ch}")
    ax[1].plot(x, [get("eebl", v, ch, "TTC+EEBL", "S3b").margin_mean for v in x], "o-", c=c, label=f"{ch}")
ax[0].set_title("S1 : fausses alertes (total sur les runs)"); ax[1].set_title("S3b : marge avant le conducteur (s)")
for a_ in ax:
    a_.axvline(EEBL0, c="gray", ls=":"); a_.set_xlabel("seuil EEBL (m/s2)"); a_.grid(alpha=.3); a_.legend()
plt.tight_layout(); plt.savefig(ROOT / "results" / "s8_eebl_sweep.png", dpi=130)

fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
for ax_, study, vals, xl in ((axes[0], "delay", rb["delays"], "delai de transmission (s)"),
                             (axes[1], "loss", rb["loss_rates"], "taux de perte")):
    for scn, c in (("S3", "tab:green"), ("S3b", "tab:red")):
        m = [get(study, v, "B", "TTC+EEBL", scn) for v in vals]
        ax_.errorbar(vals, [q.margin_mean for q in m], yerr=[q.margin_ci for q in m], fmt="o-", c=c,
                     capsize=3, label=f"B {scn}")
        ax_.axhline(get("ref", np.nan, "A", "TTC+EEBL", scn).margin_mean, c=c, ls="--", label=f"A {scn} (ref)")
    ax_.set_xlabel(xl); ax_.grid(alpha=.3)
axes[0].set_ylabel("marge avant le conducteur (s)"); axes[0].legend(fontsize=8)
fig.suptitle("Robustesse du V2V (TTC+EEBL) : marge moyenne +- IC95")
plt.tight_layout(); plt.savefig(ROOT / "results" / "s8_robustness.png", dpi=130)
print(f"Graphiques : results\\s8_eebl_sweep.png, results\\s8_robustness.png ; table : results\\s8_robustness.csv")
