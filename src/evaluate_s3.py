"""Rejoue le journal S3 a travers les canaux A (capteur local) et B (V2V), N graines.
Meme moteur de risque et memes seuils pour les deux canaux."""
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import yaml

sys.path.insert(0, str(Path(__file__).parent))
from channels import local_sensor, v2v_receiver
from risk_engine import ALERT, VIGILANCE, RiskEngine, ttc_predictive

ROOT = Path(__file__).resolve().parents[1]
cfg = yaml.safe_load((ROOT / "config" / "default.yaml").read_text(encoding="utf-8"))
r, s3 = cfg["risk"], cfg["s3"]
df = pd.read_csv(ROOT / "results" / f"s3_seed{cfg['seed']}.csv")
t_brake = s3["leader_brake_time"]
t_react = t_brake + s3["follower_reaction_time"]       # instant ou le conducteur freine


def run_detector(samples):
    """samples : liste de (gap, v_l, a_l) ou None, un par pas. Retourne les niveaux."""
    eng = RiskEngine(r["ttc_vigilance"], r["ttc_alert"], r["min_consecutive"])
    levels = []
    for row, smp in zip(df.itertuples(), samples):
        ttc = None if smp is None else ttc_predictive(smp[0], row.follower_v, smp[1], smp[2])
        levels.append(eng.update(ttc))
    return np.array(levels)


def metrics(levels):
    t = df["t"].to_numpy()
    def first(level):
        idx = np.where(levels >= level)[0]
        return float(t[idx[0]]) if len(idx) else np.nan
    false_steps = int(np.sum((levels >= VIGILANCE) & (t < t_brake)))
    return first(VIGILANCE), first(ALERT), false_steps


# ---- reference ideale : donnees exactes ----
truth = [(g, lv, la) for g, lv, la in zip(df.gap, df.leader_v, df.leader_a)]
ideal = metrics(run_detector(truth))

# ---- canaux bruites sur N graines ----
res = {"A (capteur local)": [], "B (V2V)": []}

for k in range(cfg["evaluation"]["n_seeds"]):
    seed = cfg["seed"] + k

    res["A (capteur local)"].append(
        metrics(run_detector(
            local_sensor(df, cfg, np.random.default_rng(seed))
        ))
    )

    loss_seed, noise_seed = np.random.SeedSequence(
        10_000 + seed
    ).spawn(2)

    res["B (V2V)"].append(
        metrics(run_detector(
            v2v_receiver(
                df,
                cfg,
                loss_rng=np.random.default_rng(loss_seed),
                noise_rng=np.random.default_rng(noise_seed)
            )
        ))
    )
    
print(f"Freinage du leader : t = {t_brake:.1f} s | reaction du conducteur : t = {t_react:.1f} s")
print("Marge = (instant de reaction du conducteur) - (instant de l'alerte) ; > 0 = alerte AVANT le conducteur\n")
print(f"{'Canal':20s} {'Vigilance (s)':>14s} {'Alerte (s)':>12s} {'Marge alerte':>14s} {'Faux pas':>9s} {'Manquees':>9s}")
print(f"{'Reference exacte':20s} {ideal[0]:14.2f} {ideal[1]:12.2f} {t_react - ideal[1]:+14.2f} {ideal[2]:9d} {'-':>9s}")
for name, rows in res.items():
    a = np.array(rows, dtype=float)
    missed = int(np.isnan(a[:, 1]).sum())
    print(f"{name:20s} {np.nanmean(a[:,0]):14.2f} {np.nanmean(a[:,1]):12.2f} "
          f"{t_react - np.nanmean(a[:,1]):+14.2f} {int(a[:,2].sum()):9d} {missed:9d}")
print(f"\n(moyennes sur {cfg['evaluation']['n_seeds']} graines ; 'Faux pas' = pas de temps en vigilance/alerte avant le freinage)")
print(f"Ecart-type alerte : A = {np.nanstd([x[1] for x in res['A (capteur local)']]):.3f} s, "
      f"B = {np.nanstd([x[1] for x in res['B (V2V)']]):.3f} s")