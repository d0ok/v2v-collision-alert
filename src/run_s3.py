"""Scenario S3 : le vehicule de tete freine brusquement, le suiveur reagit avec retard.

Les deux vehicules sont pilotes par script (speedMode 0) afin de produire une
situation critique : le modele de poursuite par defaut de SUMO evite les collisions.
Aucune alerte ici : on genere seulement la situation et on enregistre les donnees.
"""
import csv
import shutil
import subprocess
from pathlib import Path

import traci
import yaml

ROOT = Path(__file__).resolve().parents[1]
cfg = yaml.safe_load((ROOT / "config" / "default.yaml").read_text(encoding="utf-8"))
s3 = cfg["s3"]
dt = cfg["step_length"]
L_LEN = cfg["vehicle"]["length"]
CRUISE = cfg["vehicle"]["cruise_speed"]

scen = ROOT / "scenarios" / "s3"
scen.mkdir(parents=True, exist_ok=True)
(ROOT / "results").mkdir(exist_ok=True)

# ---- 1. Fichiers SUMO generes a partir de la configuration ----
(scen / "s3.nod.xml").write_text(
    f'<nodes><node id="A" x="0" y="0"/><node id="B" x="{cfg["road_length"]}" y="0"/></nodes>')
(scen / "s3.edg.xml").write_text(
    '<edges><edge id="road" from="A" to="B" numLanes="1" speed="33.33"/></edges>')

follower_pos = s3["leader_start_pos"] - L_LEN - s3["initial_gap"]
(scen / "s3.rou.xml").write_text(f"""<routes>
  <vType id="car" length="{L_LEN}" accel="2.6" decel="4.5" emergencyDecel="9"
         sigma="0" tau="1.0" maxSpeed="{CRUISE}" speedFactor="1" speedDev="0"/>
  <route id="r0" edges="road"/>
  <vehicle id="leader" type="car" route="r0" depart="0"
           departPos="{s3['leader_start_pos']}" departSpeed="{CRUISE}"/>
  <vehicle id="follower" type="car" route="r0" depart="0"
           departPos="{follower_pos}" departSpeed="{CRUISE}"/>
</routes>""")

subprocess.run([shutil.which("netconvert"), "-n", str(scen / "s3.nod.xml"),
                "-e", str(scen / "s3.edg.xml"), "-o", str(scen / "s3.net.xml")],
               check=True, capture_output=True)

# ---- 2. Simulation ----
traci.start([shutil.which("sumo"), "-n", str(scen / "s3.net.xml"), "-r", str(scen / "s3.rou.xml"),
             "--step-length", str(dt), "--seed", str(cfg["seed"]),
             "--collision.action", "warn", "--no-step-log", "true"])

traci.simulationStep()                       # insere les vehicules
assert {"leader", "follower"} <= set(traci.vehicle.getIDList()), "vehicules non inseres"
for vid in ("leader", "follower"):
    traci.vehicle.setSpeedMode(vid, 0)       # pilotage manuel de la vitesse

v_lead = v_fol = CRUISE
rows = []
for _ in range(int(cfg["sim_end"] / dt)):
    t = traci.simulation.getTime()
    if t >= s3["leader_brake_time"]:
        v_lead = max(0.0, v_lead - s3["leader_decel"] * dt)
    if t >= s3["leader_brake_time"] + s3["follower_reaction_time"]:
        v_fol = max(0.0, v_fol - s3["follower_decel"] * dt)
    traci.vehicle.setSpeed("leader", v_lead)
    traci.vehicle.setSpeed("follower", v_fol)
    traci.simulationStep()

    lx = traci.vehicle.getLanePosition("leader")
    fx = traci.vehicle.getLanePosition("follower")
    gap = lx - L_LEN - fx
    closing = traci.vehicle.getSpeed("follower") - traci.vehicle.getSpeed("leader")
    ttc = gap / closing if (closing > 0 and gap > 0) else ""
    rows.append({
        "t": round(traci.simulation.getTime(), 2),
        "leader_x": round(lx, 3), "leader_v": round(traci.vehicle.getSpeed("leader"), 3),
        "leader_a": round(traci.vehicle.getAcceleration("leader"), 3),
        "follower_x": round(fx, 3), "follower_v": round(traci.vehicle.getSpeed("follower"), 3),
        "follower_a": round(traci.vehicle.getAcceleration("follower"), 3),
        "gap": round(gap, 3), "closing_speed": round(closing, 3),
        "ttc": round(ttc, 3) if ttc != "" else "",
        "collision": int(traci.simulation.getCollidingVehiclesNumber() > 0),
    })
traci.close()

# ---- 3. Journal CSV et resume ----
out = ROOT / "results" / f"s3_seed{cfg['seed']}.csv"
with out.open("w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader(); w.writerows(rows)

ttcs = [r["ttc"] for r in rows if r["ttc"] != ""]
print(f"Journal ecrit : {out}")
print(f"Ecart minimal            : {min(r['gap'] for r in rows):.2f} m")
print(f"TTC minimal              : {min(ttcs):.2f} s" if ttcs else "TTC minimal              : n/a")
print(f"Decel. max du suiveur    : {-min(r['follower_a'] for r in rows):.2f} m/s2")
print(f"Collision                : {'OUI' if any(r['collision'] for r in rows) else 'non'}")