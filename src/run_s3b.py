"""Scenario S3b : freinage en chaine.
lead (tete) freine fort -> mid (milieu) reagit avec retard -> ego reagit a mid.
Du point de vue d'ego, lead est MASQUE par mid : un capteur local ne le voit pas,
un message V2V l'atteint quand meme. Vitesses pilotees par script (speedMode 0)."""
import csv
import shutil
import subprocess
from pathlib import Path

import traci
import yaml

ROOT = Path(__file__).resolve().parents[1]
cfg = yaml.safe_load((ROOT / "config" / "default.yaml").read_text(encoding="utf-8"))
p, dt = cfg["s3b"], cfg["step_length"]
L, CRUISE = cfg["vehicle"]["length"], cfg["vehicle"]["cruise_speed"]

scen = ROOT / "scenarios" / "s3b"
scen.mkdir(parents=True, exist_ok=True)
(ROOT / "results").mkdir(exist_ok=True)

t_mid = p["lead_brake_time"] + p["mid_reaction_time"]       # debut du freinage de mid
t_ego = t_mid + p["ego_reaction_time"]                      # debut du freinage d'ego
veh = {
    "lead": dict(pos=p["lead_start_pos"], t0=p["lead_brake_time"], decel=p["lead_decel"]),
    "mid":  dict(pos=p["lead_start_pos"] - L - p["gap_lead_mid"], t0=t_mid, decel=p["mid_decel"]),
}
veh["ego"] = dict(pos=veh["mid"]["pos"] - L - p["gap_mid_ego"], t0=t_ego, decel=p["ego_decel"])

(scen / "s3b.nod.xml").write_text(
    f'<nodes><node id="A" x="0" y="0"/><node id="B" x="{cfg["road_length"]}" y="0"/></nodes>')
(scen / "s3b.edg.xml").write_text(
    '<edges><edge id="road" from="A" to="B" numLanes="1" speed="33.33"/></edges>')
routes = [f'''<routes>
  <vType id="car" length="{L}" accel="2.6" decel="4.5" emergencyDecel="9"
         sigma="0" tau="1.0" maxSpeed="{CRUISE}" speedFactor="1" speedDev="0"/>
  <route id="r0" edges="road"/>''']
for name, v in veh.items():
    routes.append(f'  <vehicle id="{name}" type="car" route="r0" depart="0" '
                  f'departPos="{v["pos"]}" departSpeed="{CRUISE}"/>')
routes.append("</routes>")
(scen / "s3b.rou.xml").write_text("\n".join(routes))

subprocess.run([shutil.which("netconvert"), "-n", str(scen / "s3b.nod.xml"),
                "-e", str(scen / "s3b.edg.xml"), "-o", str(scen / "s3b.net.xml")],
               check=True, capture_output=True)

traci.start([shutil.which("sumo"), "-n", str(scen / "s3b.net.xml"), "-r", str(scen / "s3b.rou.xml"),
             "--step-length", str(dt), "--seed", str(cfg["seed"]),
             "--collision.action", "warn", "--no-step-log", "true"])
traci.simulationStep()
assert set(veh) <= set(traci.vehicle.getIDList()), "vehicules non inseres"
for name in veh:
    traci.vehicle.setSpeedMode(name, 0)

speed = {name: CRUISE for name in veh}
rows = []
for _ in range(int(cfg["sim_end"] / dt)):
    t = traci.simulation.getTime()
    for name, v in veh.items():
        if t >= v["t0"]:
            speed[name] = max(0.0, speed[name] - v["decel"] * dt)
        traci.vehicle.setSpeed(name, speed[name])
    traci.simulationStep()
    row = {"t": round(traci.simulation.getTime(), 2)}
    for name in veh:
        row[f"{name}_x"] = round(traci.vehicle.getLanePosition(name), 3)
        row[f"{name}_v"] = round(traci.vehicle.getSpeed(name), 3)
        row[f"{name}_a"] = round(traci.vehicle.getAcceleration(name), 3)
    row["gap_ego_mid"] = round(row["mid_x"] - L - row["ego_x"], 3)
    row["gap_mid_lead"] = round(row["lead_x"] - L - row["mid_x"], 3)
    colliding = set(traci.simulation.getCollidingVehiclesIDList())
    row["collision_ego"] = int("ego" in colliding)
    row["collision_any"] = int(len(colliding) > 0)
    rows.append(row)
traci.close()

out = ROOT / "results" / f"s3b_seed{cfg['seed']}.csv"
with out.open("w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader(); w.writerows(rows)

print(f"Journal ecrit : {out}")
print(f"Freinages : lead t={p['lead_brake_time']:.1f} s | mid t={t_mid:.1f} s | ego t={t_ego:.1f} s")
print(f"Ecart minimal ego-mid    : {min(r['gap_ego_mid'] for r in rows):.2f} m")
print(f"Ecart minimal mid-lead   : {min(r['gap_mid_lead'] for r in rows):.2f} m")
print(f"Collision impliquant ego : {'OUI' if any(r['collision_ego'] for r in rows) else 'non'}")
print(f"Collision quelconque     : {'OUI' if any(r['collision_any'] for r in rows) else 'non'}")