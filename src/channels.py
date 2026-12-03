"""Canaux d'information rejoues a partir de la verite terrain (journal SUMO).

Comme les alertes ne modifient pas la conduite, on simule une fois puis on rejoue
le meme journal a travers chaque canal avec un bruit different par graine.
Chaque canal renvoie, a chaque pas : (gap, v_cible, a_cible) estimes, ou None.
Les colonnes du journal sont nommees <vehicule>_x, <vehicule>_v, <vehicule>_a.
"""
import numpy as np


def _arrays(df, target, ego):
    return (df["t"].to_numpy(), df[f"{target}_x"].to_numpy(), df[f"{target}_v"].to_numpy(),
            df[f"{target}_a"].to_numpy(), df[f"{ego}_x"].to_numpy(), df[f"{ego}_v"].to_numpy())


def extrapolate(x, v, a, age):
    """Position de la cible 'age' secondes apres l'emission (acceleration constante, arret possible)."""
    if a < 0 and v > 0:
        t_stop = v / -a
        if age >= t_stop:
            return x + v * v / (2 * -a), 0.0, 0.0
    v_new = max(0.0, v + a * age)
    return x + v * age + 0.5 * a * age ** 2, v_new, a


def local_sensor(df, cfg, rng, target="leader", ego="follower", visible=None):
    """Canal A : radar frontal. Mesure gap et vitesse relative (bruitees), portee limitee.
    L'acceleration de la cible est ESTIMEE par regression sur une fenetre glissante.
    `visible` (optionnel) : tableau de booleens, False = cible masquee."""
    s, dt, L = cfg["sensor"], cfg["step_length"], cfg["vehicle"]["length"]
    every = max(1, round(1 / (s["rate_hz"] * dt)))
    n_win = max(3, int(s["accel_window"] / (every * dt)) + 1)
    t, tx, tv, ta, ex, ev = _arrays(df, target, ego)
    gaps, closing = tx - L - ex, ev - tv
    out, hist, last = [], [], None
    for i in range(len(t)):
        seen = gaps[i] <= s["range_m"] and (visible is None or bool(visible[i]))
        if not seen:
            last, hist = None, []              # cible perdue : on repart de zero
        elif i % every == 0:
            gap = gaps[i] + rng.normal(0, s["sigma_gap"])
            v_t = ev[i] - (closing[i] + rng.normal(0, s["sigma_speed"]))
            hist = (hist + [(t[i], v_t)])[-n_win:]
            a_t = float(np.polyfit(*zip(*hist), 1)[0]) if len(hist) >= 3 else 0.0
            last = (gap, v_t, a_t)
        out.append(last)                       # entre deux mesures : derniere valeur
    return out



def v2v_receiver(df, cfg, loss_rng, noise_rng, target="leader", ego="follower"):
    """Canal B : l'ego utilise le dernier message V2V valide recu de la cible.
    Le V2V ne depend pas de la ligne de vue : une cible masquee reste recue.
    Les pertes et les bruits utilisent des generateurs aleatoires independants.
    """
    c, dt, L = cfg["v2v"], cfg["step_length"], cfg["vehicle"]["length"]
    every = max(1, round(1 / (c["rate_hz"] * dt)))
    t, tx, tv, ta, ex, ev = _arrays(df, target, ego)

    msgs = []  # (arrivee, t_gen, x, v, a)

    for i in range(len(t)):
        if i % every:
            continue

        # Generer le bruit meme si le paquet sera ensuite perdu.
        noise_pos = noise_rng.normal(0, c["sigma_pos"])
        noise_speed = noise_rng.normal(0, c["sigma_speed"])
        noise_accel = noise_rng.normal(0, c["sigma_accel"])

        # La decision de perte utilise un flux independant.
        if loss_rng.random() < c["loss_rate"]:
            continue

        msgs.append((
            t[i] + c["delay"],
            t[i],
            tx[i] + noise_pos,
            max(0.0, tv[i] + noise_speed),
            ta[i] + noise_accel
        ))

    out, k, best = [], 0, None

    for i in range(len(t)):
        while k < len(msgs) and msgs[k][0] <= t[i] + 1e-9:
            best = msgs[k]
            k += 1

        if best is None or t[i] - best[1] > c["validity"]:
            out.append(None)
            continue

        x, v, a = extrapolate(best[2], best[3], best[4], t[i] - best[1])
        out.append((x - L - ex[i], v, a))

    return out
