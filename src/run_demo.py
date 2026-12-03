
"""Visual demonstration of the S3 scenario using SUMO-GUI and TraCI."""

import shutil
import sys
from pathlib import Path

import traci

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_scenarios as scenarios


def create_road_markings(markings_file):
    """Generate longitudinal dashed markings along the 4 km road."""
    with open(markings_file, "w", encoding="utf-8") as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        f.write("<additional>\n")

        for i, x in enumerate(range(0, 4000, 15)):
            f.write(
                f'    <poly id="dash_{i}" '
                f'color="255,255,255" fill="true" layer="100" '
                f'shape="{x},-1.7 {x},-1.5 '
                f'{x + 5},-1.5 {x + 5},-1.7"/>\n'
            )

        f.write("</additional>\n")


def main():
    network_file = scenarios.SCEN_DIR / "s7.net.xml"
    markings_file = scenarios.SCEN_DIR / "road_markings.add.xml"

    if not network_file.exists():
        raise FileNotFoundError(f"SUMO network not found: {network_file}")

    seed = scenarios.cfg["seed"]
    import numpy as np

    rng = np.random.default_rng([seed, 3])
    vehicles, t_ego, params = scenarios.gen_s3(rng)

    print("Scenario: S3")
    print("Parameters:", params)
    print(f"Ego braking time: {t_ego:.2f} s")

    # Generate route file
    L = scenarios.L
    route_lines = [
        "<routes>",
        f'<vType id="car" length="{L}" accel="2.6" decel="4.5" '
        f'emergencyDecel="9" sigma="0" tau="1.0" maxSpeed="40" '
        f'speedFactor="1" speedDev="0"/>',
        '<route id="r0" edges="road"/>'
    ]

    for name, vehicle in vehicles.items():
        route_lines.append(
            f'<vehicle id="{name}" type="car" route="r0" depart="0" '
            f'departPos="{vehicle["pos"]:.3f}" '
            f'departSpeed="{vehicle["v0"]:.3f}" insertionChecks="none"/>'
        )

    route_lines.append("</routes>")

    route_file = scenarios.SCEN_DIR / "demo_s3.rou.xml"
    route_file.write_text("\n".join(route_lines), encoding="utf-8")

    # Generate all road markings
    create_road_markings(markings_file)

    # Locate SUMO-GUI
    gui = shutil.which("sumo-gui")
    if not gui:
        raise RuntimeError("SUMO-GUI executable not found.")

    # Launch SUMO-GUI
    traci.start([
        gui,
        "-n", str(network_file),
        "-r", str(route_file),
        "--additional-files", str(markings_file),
        "--step-length", str(scenarios.dt),
        "--delay", "250",
        "--seed", str(seed),
        "--collision.action", "warn",
        "--no-step-log", "true",
        "--no-warnings", "true",
    ])

    try:
        traci.simulationStep()
        traci.gui.trackVehicle("View #0", "ego")
        traci.gui.setZoom("View #0", 3500)

        print("Vehicles in SUMO:", traci.vehicle.getIDList())

        assert set(vehicles) <= set(traci.vehicle.getIDList()), (
            "Some vehicles were not inserted."
        )

        for name in vehicles:
            traci.vehicle.setSpeedMode(name, 0)

        speed = {name: v["v0"] for name, v in vehicles.items()}
        duration = int(scenarios.cfg["sim_end"] / scenarios.dt)

        for _ in range(duration):
            t = traci.simulation.getTime()

            for name, vehicle in vehicles.items():
                if (
                    vehicle["t0"] is not None
                    and t >= vehicle["t0"] - 1e-9
                    and speed[name] > vehicle["target"]
                ):
                    speed[name] = max(
                        vehicle["target"],
                        speed[name] - vehicle["decel"] * scenarios.dt
                    )

                traci.vehicle.setSpeed(name, speed[name])

            traci.simulationStep()

    finally:
        traci.close()

    print("S3 visual demonstration finished.")


if __name__ == "__main__":
    main()
