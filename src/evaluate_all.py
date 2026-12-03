"""Etape 7 : mesure A (capteur local) vs B (V2V) sur S1, S2, S3, S3b, N graines.

- Verite terrain (cahier des charges 8.3) : collision SUMO, OU deceleration d'un vehicule > 6 m/s2,
  OU DRAC > 3.35 m/s2. Aucun seuil du detecteur n'intervient.
- Appariement : une alerte (passage au niveau "alerte") est un vrai positif si elle tombe dans
  [debut - 10 s, fin] d'un episode ; sinon fausse alerte. Episode sans alerte = manque.
- Meme detecteur, memes seuils, memes graines de bruit pour A et B (comparaison appariee, 8.4).
Sorties : tableaux imprimes, results/s7_summary.csv, results/s7_sweep.csv, results/s7_boxplots.png
"""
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
from channels import local_sensor, v2v_receiver
from risk_engine import ALERT, RiskEngine, ttc_predictive

ROOT = Path(__file__).resolve().parents[1]
cfg = yaml.safe_load((ROOT / "config" / "default.yaml").read_text(encoding="utf-8"))
r, gt, N = cfg["risk"], cfg["ground_truth"], cfg["evaluation"]["n_seeds"]
L = cfg["vehicle"]["length"]
OUT = ROOT / "results" / "s7"
SCENARIOS = ["S1", "S2", "S3", "S3b"]
DETECTORS = {"TTC": False, "TTC+EEBL": True}
BASE = r["ttc_alert"]
THRESHOLDS = sorted(set(cfg["evaluation_sweep"]["alert_thresholds"] + [BASE]))
params = pd.read_csv(OUT / "params.csv")


# ---------------- verite terrain ----------------
def find_episodes(df, names):
    t = df["t"].to_numpy()
    crit = df["collision_any"].to_numpy().astype(bool)
    for n in names:                                              # deceleration > seuil
        crit |= (-df[f"{n}_a"].to_numpy()) > gt["decel_thresh"]
    for lead, fol in zip(names[:-1], names[1:]):                 # DRAC de chaque paire
        gap = df[f"{lead}_x"].to_numpy() - L - df[f"{fol}_x"].to_numpy()
        closing = df[f"{fol}_v"].to_numpy() - df[f"{lead}_v"].to_numpy()
        ok = (gap > 0) & (closing > 0)
        drac = np.where(ok, closing ** 2 / (2 * np.where(ok, gap, 1.0)), 0.0)
        crit |= drac > gt["drac_thresh"]
    eps = []
    for i in np.flatnonzero(crit):
        if eps and t[i] - eps[-1][1] <= gt["merge_gap"] + 1e-9:
            eps[-1][1] = t[i]
        else:
            eps.append([t[i], t[i]])
    return eps


# ---------------- detecteur ----------------
def prepare(per_target, ego_v):
    """Series TTC (min sur les cibles percues) et drapeau EEBL, independantes du seuil."""
    n = len(ego_v)
    ttc, eebl = np.full(n, np.nan), np.zeros(n, bool)
    for samples in per_target:
        for i, s in enumerate(samples):
            if s is None:
                continue
            gap, v, a = s
            q = ttc_predictive(gap, ego_v[i], v, a, r.get("min_ego_speed", 0.0))
            if np.isnan(ttc[i]) or q < ttc[i]:
                ttc[i] = q
            if a <= -r["eebl_decel"] and gap <= r["eebl_range_m"]:
                eebl[i] = True
    return ttc, eebl


def alert_times(t, ttc, eebl, use_eebl, thr):
    eng = RiskEngine(r["ttc_vigilance"], thr, r["min_consecutive"])
    out, last_on = [], -1e9
    for ti, x, e in zip(t, ttc, eebl):
        lv = eng.update(float(x), bool(e) and use_eebl)
        if lv >= ALERT:
            if ti - last_on > gt["alert_rearm"]:
                out.append(float(ti))
            last_on = ti
    return out



def score(alerts, eps, t_react):
    w = gt["window"]

    # Preserve the original alert-level classification.
    tp = sum(any(s - w <= a <= e for s, e in eps) for a in alerts)

    # One-to-one episode matching with maximum-cardinality assignment.
    episode_to_alert = {}

    def assign(alert_idx, visited):
        a = alerts[alert_idx]

        candidates = sorted(
            (
                j for j, (s, e) in enumerate(eps)
                if s - w <= a <= e
            ),
            key=lambda j: (eps[j][1], eps[j][0])
        )

        for j in candidates:
            if j in visited:
                continue

            visited.add(j)
            previous_alert = episode_to_alert.get(j)

            if previous_alert is None or assign(previous_alert, visited):
                episode_to_alert[j] = alert_idx
                return True

        return False

    for alert_idx in sorted(range(len(alerts)), key=lambda i: alerts[i]):
        assign(alert_idx, set())

    detected = len(episode_to_alert)

    # Preserve the original first-episode anticipation and margin metrics.
    antic, margin = np.nan, np.nan
    if eps:
        s, e = eps[0]
        hit = [a for a in alerts if s - w <= a <= e]
        if hit:
            antic = s - hit[0]
            margin = t_react - hit[0]

    return dict(
        n_ep=len(eps),
        detected=detected,
        n_alerts=len(alerts),
        tp=tp,
        fa=len(alerts) - tp,
        antic=antic,
        margin=margin
    )


# ---------------- boucle principale ----------------
records = []
for scn in SCENARIOS:
    for k in range(N):
        prm = params[(params.scenario == scn) & (params.k == k)].iloc[0]
        names = prm["order"].split(",")
        ego, ahead = names[-1], names[:-1]
        df = pd.read_csv(OUT / f"{scn}_k{k:02d}.csv")
        t, ego_v = df["t"].to_numpy(), df[f"{ego}_v"].to_numpy()
        eps = find_episodes(df, names)

        seed = cfg["seed"] + k  # Same simulation seed for A and B

        # Independent, reproducible random streams for each V2V target
        target_seeds = np.random.SeedSequence(seed).spawn(len(ahead))

        per_target = []

        for n, target_seed in zip(ahead, target_seeds):
            loss_seed, noise_seed = target_seed.spawn(2)

            per_target.append(
                v2v_receiver(
                    df,
                    cfg,
                    loss_rng=np.random.default_rng(loss_seed),
                    noise_rng=np.random.default_rng(noise_seed),
                    target=n,
                    ego=ego
                )
            )
        chans = {
            "A": prepare([
                local_sensor(
                    df,
                    cfg,
                    np.random.default_rng(seed),
                    target=names[-2],
                    ego=ego
                )
            ], ego_v),

            "B": prepare(per_target, ego_v),
        }
        
        for ch, (ttc, eebl) in chans.items():
            for det, use in DETECTORS.items():
                for thr in THRESHOLDS:
                    al = alert_times(t, ttc, eebl, use, thr)
                    records.append(dict(scn=scn, k=k, chan=ch, det=det, thr=thr,
                                        **score(al, eps, prm["t_ego_brake"])))
rec = pd.DataFrame(records)


# ---------------- agregation ----------------
def ci95(x):
    x = np.asarray(x, float)
    x = x[~np.isnan(x)]
    if len(x) < 2:
        return (float(x.mean()) if len(x) else np.nan), np.nan
    h = stats.t.ppf(0.975, len(x) - 1) * x.std(ddof=1) / np.sqrt(len(x))
    return float(x.mean()), float(h)


def agg(sub):
    n_ep, det, na, tp = sub.n_ep.sum(), sub.detected.sum(), sub.n_alerts.sum(), sub.tp.sum()
    am, ah = ci95(sub.antic)
    mm, mh = ci95(sub.margin)
    return dict(runs_with_ep=int((sub.n_ep > 0).sum()), episodes=int(n_ep), detected=int(det),
                recall=det / n_ep if n_ep else np.nan, alerts=int(na), tp=int(tp),
                precision=tp / na if na else np.nan, false_alerts=int(sub.fa.sum()),
                antic_mean=am, antic_ci=ah, margin_mean=mm, margin_ci=mh)


def fmt(x, spec):
    return "  n/a" if x is None or (isinstance(x, float) and np.isnan(x)) else format(x, spec)


rows = []
for (scn, ch, det, thr), sub in rec.groupby(["scn", "chan", "det", "thr"]):
    rows.append(dict(scn=scn, chan=ch, det=det, thr=thr, **agg(sub)))
summary = pd.DataFrame(rows)
(ROOT / "results").mkdir(exist_ok=True)
summary.to_csv(ROOT / "results" / "s7_sweep.csv", index=False)
base = summary[summary.thr == BASE].drop(columns="thr")
base.to_csv(ROOT / "results" / "s7_summary.csv", index=False)

print(f"=== Resultats a ttc_alert = {BASE} s, {N} graines par scenario ===")
print("Episode critique = collision OU decel > "
      f"{gt['decel_thresh']} m/s2 OU DRAC > {gt['drac_thresh']} m/s2. Alerte = niveau 'alerte' (re-armement {gt['alert_rearm']} s).")
print("Anticipation = debut de l'episode - premiere alerte (negatif = alerte en retard).")
print("Marge = instant de freinage du conducteur ego - premiere alerte (> 0 = alerte avant le conducteur).\n")
for scn in SCENARIOS:
    b = base[base.scn == scn]
    e0 = b.iloc[0]
    print(f"--- {scn} : {int(e0.runs_with_ep)}/{N} runs avec episode critique, {int(e0.episodes)} episodes ---")
    print(f"{'Canal / detecteur':14s} {'Rappel':>8s} {'Precision':>10s} {'Alertes':>8s} {'Fausses':>8s} "
          f"{'Anticipation (s) [IC95]':>26s} {'Marge (s) [IC95]':>22s}")
    for ch in ("A", "B"):
        for det in DETECTORS:
            x = b[(b.chan == ch) & (b.det == det)].iloc[0]
            rc = f"{x.detected}/{x.episodes}" if x.episodes else "n/a"
            pr = f"{x.tp}/{x.alerts}" if x.alerts else "n/a"
            ant = f"{fmt(x.antic_mean, '+.2f')} [{fmt(x.antic_ci, '.2f')}]"
            mar = f"{fmt(x.margin_mean, '+.2f')} [{fmt(x.margin_ci, '.2f')}]"
            print(f"{ch + '  ' + det:14s} {rc:>8s} {pr:>10s} {x.alerts:8d} {x.false_alerts:8d} {ant:>26s} {mar:>22s}")
    print()

# ---------------- test de Wilcoxon apparie (A vs B) ----------------
print("=== Test de Wilcoxon apparie A vs B (par graine) ===")
print(f"{'Scenario':8s} {'Detecteur':10s} {'Mesure':13s} {'n paires':>9s} {'B - A moyen (s)':>16s} {'p':>8s}")
for scn in SCENARIOS:
    for det in DETECTORS:
        for col, lab in (("antic", "anticipation"), ("margin", "marge")):
            a = rec[(rec.scn == scn) & (rec.chan == "A") & (rec.det == det) & (rec.thr == BASE)].set_index("k")[col]
            b = rec[(rec.scn == scn) & (rec.chan == "B") & (rec.det == det) & (rec.thr == BASE)].set_index("k")[col]
            both = pd.concat([a, b], axis=1, keys=["A", "B"]).dropna()
            if col == "margin":
                continue                       # marge = anticipation + constante par run : meme test
            if len(both) < 5:
                print(f"{scn:8s} {det:10s} {lab:13s} {len(both):9d} {'n/a':>16s} {'n/a':>8s}")
                continue
            d = both.B - both.A
            try:
                p = stats.wilcoxon(both.B, both.A).pvalue
            except ValueError:                 # toutes les differences sont nulles
                p = np.nan
            ptxt = "n/a" if np.isnan(p) else ("<1e-4" if p < 1e-4 else f"{p:.4f}")
            print(f"{scn:8s} {det:10s} {lab:13s} {len(both):9d} {d.mean():+16.2f} {ptxt:>8s}")
print("(B - A > 0 : B alerte plus tot que A. 'n/a' : moins de 5 paires ou differences toutes nulles.)\n")

# ---------------- balayage du seuil d'alerte ----------------
print("=== Balayage du seuil d'alerte TTC (detecteur TTC seul, puis TTC+EEBL) ===")
print("Pour chaque seuil : rappel (episodes detectes/total) et fausses alertes (total sur les runs), canaux A / B.\n")
for det in DETECTORS:
    print(f"--- detecteur {det} ---")
    print(f"{'Scenario':8s} {'seuil':>6s} | {'A rappel':>9s} {'A fausses':>10s} {'A antic.':>9s} | "
          f"{'B rappel':>9s} {'B fausses':>10s} {'B antic.':>9s}")
    for scn in SCENARIOS:
        for thr in THRESHOLDS:
            a = summary[(summary.scn == scn) & (summary.chan == "A") & (summary.det == det) & (summary.thr == thr)].iloc[0]
            b = summary[(summary.scn == scn) & (summary.chan == "B") & (summary.det == det) & (summary.thr == thr)].iloc[0]
            ra = f"{a.detected}/{a.episodes}" if a.episodes else "n/a"
            rb = f"{b.detected}/{b.episodes}" if b.episodes else "n/a"
            mark = " <- actuel" if abs(thr - BASE) < 1e-9 else ""
            print(f"{scn:8s} {thr:6.1f} | {ra:>9s} {a.false_alerts:10d} {fmt(a.antic_mean, '+.2f'):>9s} | "
                  f"{rb:>9s} {b.false_alerts:10d} {fmt(b.antic_mean, '+.2f'):>9s}{mark}")
        print()

# ---------------- boites a moustaches ----------------
fig, axes = plt.subplots(1, 4, figsize=(13, 4), sharey=True)
for ax, scn in zip(axes, SCENARIOS):
    data, labels = [], []
    for ch in ("A", "B"):
        x = rec[(rec.scn == scn) & (rec.chan == ch) & (rec.det == "TTC+EEBL") & (rec.thr == BASE)].antic.dropna().to_numpy()
        data.append(x); labels.append(f"{ch}\n(n={len(x)})")
    if any(len(d) for d in data):
        ax.boxplot([d if len(d) else [np.nan] for d in data])
        ax.set_xticklabels(labels)
    else:
        ax.text(0.5, 0.5, "aucun episode", ha="center", va="center", transform=ax.transAxes)
        ax.set_xticks([])
    ax.axhline(0, c="gray", ls=":")
    ax.set_title(scn); ax.grid(alpha=.3)
axes[0].set_ylabel("anticipation (s)  [> 0 = alerte avant l'episode]")
fig.suptitle(f"Anticipation de la premiere alerte (TTC+EEBL, seuil {BASE} s, {N} graines)")
plt.tight_layout()
plt.savefig(ROOT / "results" / "s7_boxplots.png", dpi=130)
print(f"Graphique : {ROOT / 'results' / 's7_boxplots.png'}")
print(f"Tables CSV : {ROOT / 'results' / 's7_summary.csv'}, {ROOT / 'results' / 's7_sweep.csv'}")
