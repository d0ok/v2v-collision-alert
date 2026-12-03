"""S3b : l'ego voit-il venir le freinage du leader masque ?
Compare le canal A (capteur local : ne voit que 'mid') et le canal B (V2V : recoit 'mid' et 'lead'),
avec deux detecteurs : TTC predictif seul, puis TTC predictif + regle EEBL.
Le detecteur est le meme pour A et B ; seules les cibles percues different."""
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
r, p = cfg["risk"], cfg["s3b"]
df = pd.read_csv(ROOT / "results" / f"s3b_seed{cfg['seed']}.csv")
t = df["t"].to_numpy()
ego_v = df["ego_v"].to_numpy()
t_lead = p["lead_brake_time"]
t_mid = t_lead + p["mid_reaction_time"]
t_ego = t_mid + p["ego_reaction_time"]          # instant ou le conducteur d'ego freine


def detect(per_target, use_eebl):
    """per_target : une liste d'echantillons (gap, v, a) ou None par cible percue."""
    eng = RiskEngine(r["ttc_vigilance"], r["ttc_alert"], r["min_consecutive"])
    levels = []
    for i in range(len(t)):
        ttcs, eebl = [], False
        for samples in per_target:
            s = samples[i]
            if s is None:
                continue
            gap, v, a = s
            ttcs.append(ttc_predictive(gap, ego_v[i], v, a))
            if use_eebl and a <= -r["eebl_decel"] and gap <= r["eebl_range_m"]:
                eebl = True
        levels.append(eng.update(min(ttcs) if ttcs else None, eebl))
    return np.array(levels)


def metrics(levels):
    def first(level):
        idx = np.where(levels >= level)[0]
        return float(t[idx[0]]) if len(idx) else np.nan
    return first(VIGILANCE), first(ALERT), int(np.sum((levels >= VIGILANCE) & (t < t_lead)))



def channel_A(rng):   # le radar ne voit que le vehicule du milieu
    return [local_sensor(df, cfg, rng, target="mid", ego="ego")]


def channel_B(rng):   # le V2V recoit les deux, ligne de vue ou non
    targets = ["mid", "lead"]

    root_seed = np.random.SeedSequence(
        int(rng.integers(0, 2**32, dtype=np.uint32))
    )
    target_seeds = root_seed.spawn(len(targets))

    per = []

    for target, target_seed in zip(targets, target_seeds):
        loss_seed, noise_seed = target_seed.spawn(2)

        per.append(
            v2v_receiver(
                df,
                cfg,
                loss_rng=np.random.default_rng(loss_seed),
                noise_rng=np.random.default_rng(noise_seed),
                target=target,
                ego="ego"
            )
        )

    return per


rows = {}
for label, chan, eebl in (("A  TTC seul", channel_A, False), ("B  TTC seul", channel_B, False),
                          ("A  TTC + EEBL", channel_A, True), ("B  TTC + EEBL", channel_B, True)):
    res = [metrics(detect(chan(np.random.default_rng(cfg["seed"] + k)), eebl))
           for k in range(cfg["evaluation"]["n_seeds"])]
    rows[label] = np.array(res, dtype=float)

print(f"lead freine t = {t_lead:.1f} s | mid freine t = {t_mid:.1f} s | conducteur d'ego freine t = {t_ego:.1f} s")
print("Marge = (instant de reaction du conducteur d'ego) - (instant de l'alerte) ; > 0 = alerte AVANT le conducteur\n")
print(f"{'Canal / detecteur':18s} {'Vigilance (s)':>14s} {'Alerte (s)':>11s} {'Marge alerte':>13s} {'Faux pas':>9s} {'Manquees':>9s}")
for label, a in rows.items():
    print(f"{label:18s} {np.nanmean(a[:,0]):14.2f} {np.nanmean(a[:,1]):11.2f} "
          f"{t_ego - np.nanmean(a[:,1]):+13.2f} {int(a[:,2].sum()):9d} {int(np.isnan(a[:,1]).sum()):9d}")
print(f"\n(moyennes sur {cfg['evaluation']['n_seeds']} graines)")
gain = np.nanmean(rows["A  TTC + EEBL"][:, 1]) - np.nanmean(rows["B  TTC + EEBL"][:, 1])
print(f"Gain V2V sur l'instant de l'alerte (EEBL) : {gain:.2f} s")