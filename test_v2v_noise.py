
import copy
import numpy as np
import pandas as pd

from channels import v2v_receiver


class RecordingNoiseRNG:
    """Enregistre chaque valeur de bruit produite."""
    def __init__(self, seed):
        self.rng = np.random.default_rng(seed)
        self.values = []

    def normal(self, loc, scale):
        value = self.rng.normal(loc, scale)
        self.values.append(value)
        return value


class RecordingLossRNG:
    """Enregistre les décisions de perte."""
    def __init__(self, seed):
        self.rng = np.random.default_rng(seed)
        self.dropped = 0
        self.total = 0

    def random(self):
        value = self.rng.random()
        self.total += 1
        return value


cfg_base = {
    "step_length": 0.1,
    "vehicle": {"length": 4.5},
    "v2v": {
        "rate_hz": 10,
        "delay": 0.1,
        "validity": 1.0,
        "loss_rate": 0.0,
        "sigma_pos": 1.5,
        "sigma_speed": 0.5,
        "sigma_accel": 0.2,
    },
}

n = 101
t = np.arange(n) * 0.1

df = pd.DataFrame({
    "t": t,
    "leader_x": 100.0 - 2.0 * t,
    "leader_v": np.full(n, 2.0),
    "leader_a": np.zeros(n),
    "follower_x": np.zeros(n),
    "follower_v": np.full(n, 10.0),
})

loss_rates = [0.0, 0.1, 0.2, 0.3]
noise_records = {}
loss_records = {}

for loss_rate in loss_rates:
    cfg = copy.deepcopy(cfg_base)
    cfg["v2v"]["loss_rate"] = loss_rate

    loss_rng = RecordingLossRNG(seed=12345)
    noise_rng = RecordingNoiseRNG(seed=67890)

    v2v_receiver(
        df,
        cfg,
        loss_rng=loss_rng,
        noise_rng=noise_rng,
    )

    noise_records[loss_rate] = noise_rng.values
    loss_records[loss_rate] = loss_rng.total

reference = noise_records[0.0]

print("=== Vérification des séquences de bruit ===")

for loss_rate in loss_rates:
    same = np.array_equal(reference, noise_records[loss_rate])
    print(
        f"Perte {loss_rate:>4.0%} : "
        f"{len(noise_records[loss_rate])} valeurs générées | "
        f"identiques à la référence : {same}"
    )

print("\n=== Vérification des décisions de perte ===")

for loss_rate in loss_rates:
    rng = np.random.default_rng(12345)
    dropped = sum(rng.random() < loss_rate for _ in range(n))
    print(
        f"Perte {loss_rate:>4.0%} : "
        f"{dropped}/{n} paquets perdus"
    )

all_equal = all(
    np.array_equal(reference, noise_records[rate])
    for rate in loss_rates
)

print("\nCONCLUSION :", "PASS" if all_equal else "FAIL")
