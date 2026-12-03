import shutil
import subprocess
from pathlib import Path

import traci

root = Path(__file__).parent
out = root / "scenarios" / "smoke"
out.mkdir(parents=True, exist_ok=True)

nod, edg = out / "smoke.nod.xml", out / "smoke.edg.xml"
net, rou = out / "smoke.net.xml", out / "smoke.rou.xml"

nod.write_text("""<nodes>
  <node id="A" x="0" y="0"/>
  <node id="B" x="2000" y="0"/>
</nodes>""")

edg.write_text("""<edges>
  <edge id="road" from="A" to="B" numLanes="1" speed="33.33"/>
</edges>""")

rou.write_text("""<routes>
  <vType id="car" accel="2.6" decel="4.5" tau="1.0" maxSpeed="33.33"/>
  <route id="r0" edges="road"/>
  <vehicle id="leader" type="car" route="r0" depart="0" departSpeed="15"/>
  <vehicle id="follower" type="car" route="r0" depart="3" departSpeed="max"/>
</routes>""")

subprocess.run([shutil.which("netconvert"), "-n", str(nod), "-e", str(edg),
                "-o", str(net)], check=True)

traci.start([shutil.which("sumo"), "-n", str(net), "-r", str(rou),
             "--step-length", "0.1", "--seed", "42"])

for step in range(100):
    traci.simulationStep()
    if step % 10 == 0:
        for vid in traci.vehicle.getIDList():
            x, _ = traci.vehicle.getPosition(vid)
            print(f"t={step/10:4.1f}s  {vid:9s} x={x:7.1f} m  v={traci.vehicle.getSpeed(vid):5.2f} m/s")

traci.close()
print("TraCI test OK")