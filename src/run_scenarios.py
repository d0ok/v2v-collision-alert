"""Etape 7 : genere les journaux S1, S2, S3, S3b pour N graines (un run SUMO par graine).

Les parametres de chaque scenario sont tires au hasard (intervalles de config, graine = seed + k),
puis les vitesses sont pilotees par script (speedMode 0), comme dans S3 et S3b.
Sortie : results/s7/<scenario>_k<kk>.csv et results/s7/params.csv
"""
import csv
import shutil
import subprocess
from pathlib import Path

import numpy as np
import traci
import yaml

ROOT = Path(__file__).resolve().parents[1]
cfg = yaml.safe_load((ROOT / "config" / "default.yaml").read_text(encoding="utf-8"))
sc, dt = cfg["scn"], cfg["step_length"]
L, CRUISE = cfg["vehicle"]["length"], cfg["vehicle"]["cruise_speed"]
N = cfg["evaluation"]["n_seeds"]
OUT = ROOT / "results" / "s7"
OUT.mkdir(parents=True, exist_ok=True)
SCEN_DIR = ROOT / "scenarios" / "s7"
SCEN_DIR.mkdir(parents=True, exist_ok=True)


def U(rng, lohi):
    return float(rng.uniform(*lohi))


def car(pos, v0, t0=None, decel=0.0, target=0.0):
    """Vehicule : position de depart, vitesse initiale, freinage (t0, decel, vitesse cible)."""
    return dict(pos=pos, v0=v0, t0=t0, decel=decel, target=target)


def gen_s1(rng):
    p = sc["s1"]
    g1, g2 = U(rng, p["gap"]), U(rng, p["gap"])
    decel, dv, t_l = U(rng, p["decel"]), U(rng, p["dv"]), U(rng, p["t_brake"])
    t_m = t_l + p["mid_reaction"]
    t_e = t_m + p["ego_reaction"]
    tgt = CRUISE - dv
    lead = 600.0
    mid = lead - L - g1
    ego = mid - L - g2
    veh = {"lead": car(lead, CRUISE, t_l, decel, tgt), "mid": car(mid, CRUISE, t_m, decel, tgt),
           "ego": car(ego, CRUISE, t_e, decel, tgt)}
    return veh, t_e, dict(gap_lm=g1, gap_me=g2, decel=decel, dv=dv, t_brake=t_l)


def gen_s2(rng):
    p = sc["s2"]
    vl, ve, g0 = U(rng, p["leader_speed"]), U(rng, p["ego_speed"]), U(rng, p["gap0"])
    gb, decel = U(rng, p["brake_gap"]), U(rng, p["ego_decel"])
    t_e = (g0 - gb) / (ve - vl)                      # instant ou l'ecart atteint brake_gap
    lead = 900.0
    veh = {"lead": car(lead, vl), "ego": car(lead - L - g0, ve, t_e, decel, vl)}
    return veh, t_e, dict(v_lead=vl, v_ego=ve, gap0=g0, brake_gap=gb, ego_decel=decel)


def gen_s3(rng):
    p = sc["s3"]
    g, dl = U(rng, p["gap"]), U(rng, p["leader_decel"])
    t_e = p["t_brake"] + p["ego_reaction"]
    lead = 600.0
    veh = {"lead": car(lead, CRUISE, p["t_brake"], dl, 0.0),
           "ego": car(lead - L - g, CRUISE, t_e, p["ego_decel"], 0.0)}
    return veh, t_e, dict(gap=g, leader_decel=dl)


def gen_s3b(rng):
    p = sc["s3b"]
    g1, g2, dl = U(rng, p["gap_lead_mid"]), U(rng, p["gap_mid_ego"]), U(rng, p["lead_decel"])
    t_m = p["t_brake"] + p["mid_reaction"]
    t_e = t_m + p["ego_reaction"]
    lead = 800.0
    mid = lead - L - g1
    veh = {"lead": car(lead, CRUISE, p["t_brake"], dl, 0.0),
           "mid": car(mid, CRUISE, t_m, p["mid_decel"], 0.0),
           "ego": car(mid - L - g2, CRUISE, t_e, p["ego_decel"], 0.0)}
    return veh, t_e, dict(gap_lm=g1, gap_me=g2, lead_decel=dl)


GENERATORS = {"S1": gen_s1, "S2": gen_s2, "S3": gen_s3, "S3b": gen_s3b}

# reseau commun (une seule route droite)
def main():
    build_network()

    all_rows = []

    for name in GENERATORS:
        for k in range(N):
            all_rows.append(run_one(name, k))

        sub = [r for r in all_rows if r["scenario"] == name]
        print(
            f"{name:4s}: {len(sub)} runs, "
            f"collisions = {sum(r['collision'] for r in sub)}"
        )

    keys = sorted(
        {k for r in all_rows for k in r},
        key=lambda s: (s not in ("scenario", "k"), s)
    )

    with (OUT / "params.csv").open(
        "w", newline="", encoding="utf-8"
    ) as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(all_rows)

    print(f"Journaux ecrits dans {OUT}")


if __name__ == "__main__":
    main()