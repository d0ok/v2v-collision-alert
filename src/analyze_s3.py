"""Applique le moteur de risque au journal S3 (donnees exactes = cas ideal)."""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
import yaml

sys.path.insert(0, str(Path(__file__).parent))
from risk_engine import RiskEngine, ALERT, VIGILANCE, NAMES

ROOT = Path(__file__).resolve().parents[1]
cfg = yaml.safe_load((ROOT / "config" / "default.yaml").read_text(encoding="utf-8"))
r, s3 = cfg["risk"], cfg["s3"]

df = pd.read_csv(ROOT / "results" / f"s3_seed{cfg['seed']}.csv")
eng = RiskEngine(r["ttc_vigilance"], r["ttc_alert"], r["min_consecutive"])
df["level"] = [eng.update(None if pd.isna(x) else x) for x in df["ttc"]]

# DRAC = deceleration requise pour eviter la collision (indicateur independant du TTC)
df["drac"] = (df["closing_speed"].clip(lower=0) ** 2 / (2 * df["gap"].clip(lower=0.1)))
df.loc[df["closing_speed"] <= 0, "drac"] = 0.0

def first(level):
    sel = df[df["level"] >= level]
    return None if sel.empty else float(sel["t"].iloc[0])

t_brake = s3["leader_brake_time"]
t_vig, t_alert = first(VIGILANCE), first(ALERT)
i_min = df["gap"].idxmin()
t_gapmin = float(df.loc[i_min, "t"])

print(f"Freinage du leader        : t = {t_brake:.1f} s")
for name, t in (("vigilance", t_vig), ("alerte", t_alert)):
    if t is None:
        print(f"Premier niveau {name:9s}: jamais atteint")
    else:
        print(f"Premier niveau {name:9s}: t = {t:.1f} s  "
              f"({t - t_brake:+.1f} s apres le freinage, {t_gapmin - t:.1f} s avant l'ecart minimal)")
print(f"Ecart minimal             : {df.loc[i_min, 'gap']:.2f} m a t = {t_gapmin:.1f} s")
print(f"DRAC maximal              : {df['drac'].max():.2f} m/s2")
print(f"TTC minimal               : {df['ttc'].min():.2f} s")
print(f"Collision                 : {'OUI' if df['collision'].any() else 'non'}")

# ---- graphique ----
fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
w = df[(df.t >= t_brake - 2) & (df.t <= t_brake + 8)]
a1.plot(w.t, w.ttc.clip(upper=10), label="TTC (s, plafonne a 10)")
a1.axhline(r["ttc_vigilance"], ls="--", c="orange", label="seuil vigilance")
a1.axhline(r["ttc_alert"], ls="--", c="red", label="seuil alerte")
a1.set_ylabel("TTC (s)"); a1.legend(loc="upper right"); a1.grid(alpha=.3)
a2.plot(w.t, w.gap, label="ecart (m)")
a2.set_ylabel("ecart (m)"); a2.set_xlabel("temps (s)"); a2.grid(alpha=.3)
for ax in (a1, a2):
    ax.axvline(t_brake, c="gray", ls=":")
    if t_vig: ax.axvline(t_vig, c="orange")
    if t_alert: ax.axvline(t_alert, c="red")
a1.set_title("S3 : TTC, niveaux de risque (orange = vigilance, rouge = alerte, gris = freinage)")
plt.tight_layout()
out = ROOT / "results" / f"s3_seed{cfg['seed']}.png"
plt.savefig(out, dpi=130)
print(f"Graphique : {out}")