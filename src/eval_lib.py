"""Fonctions communes de mesure (etape 8) : verite terrain 8.3, detecteur, appariement, agregation.
Meme logique que evaluate_all.py ; le seuil EEBL est ici un parametre (balayage)."""
import numpy as np
from scipy import stats

from risk_engine import ALERT, RiskEngine, ttc_predictive


def find_episodes(df, names, cfg):
    gt, L = cfg["ground_truth"], cfg["vehicle"]["length"]
    t = df["t"].to_numpy()
    crit = df["collision_any"].to_numpy().astype(bool)
    for n in names:                                              # deceleration > seuil
        crit |= (-df[f"{n}_a"].to_numpy()) > gt["decel_thresh"]
    for lead, fol in zip(names[:-1], names[1:]):                 # DRAC de chaque paire
        gap = df[f"{lead}_x"].to_numpy() - L - df[f"{fol}_x"].to_numpy()
        closing = df[f"{fol}_v"].to_numpy() - df[f"{lead}_v"].to_numpy()
        ok = (gap > 0) & (closing > 0)
        drac = np.where(ok, closing ** 2 / (2 * np.where(ok, gap, 1.0)), 0.0)
        crit |= drac > gt["drac_thresh"]
    eps = []
    for i in np.flatnonzero(crit):
        if eps and t[i] - eps[-1][1] <= gt["merge_gap"] + 1e-9:
            eps[-1][1] = t[i]
        else:
            eps.append([t[i], t[i]])
    return eps


def prepare(per_target, ego_v, cfg):
    """Series independantes des seuils : TTC minimal sur les cibles percues, et plus forte
    deceleration percue (a portee EEBL). Le drapeau EEBL = brake >= seuil."""
    r = cfg["risk"]
    n = len(ego_v)
    ttc, brake = np.full(n, np.nan), np.zeros(n)
    for samples in per_target:
        for i, s in enumerate(samples):
            if s is None:
                continue
            gap, v, a = s
            q = ttc_predictive(gap, ego_v[i], v, a, r.get("min_ego_speed", 0.0))
            if np.isnan(ttc[i]) or q < ttc[i]:
                ttc[i] = q
            if gap <= r["eebl_range_m"] and -a > brake[i]:
                brake[i] = -a
    return ttc, brake


def alert_times(t, ttc, brake, use_eebl, eebl_thr, cfg):
    r, gt = cfg["risk"], cfg["ground_truth"]
    eng = RiskEngine(r["ttc_vigilance"], r["ttc_alert"], r["min_consecutive"])
    out, last_on = [], -1e9
    for ti, x, b in zip(t, ttc, brake):
        lv = eng.update(float(x), bool(use_eebl and b >= eebl_thr))
        if lv >= ALERT:
            if ti - last_on > gt["alert_rearm"]:
                out.append(float(ti))
            last_on = ti
    return out



def score(alerts, eps, t_react, cfg):
    w = cfg["ground_truth"]["window"]

    # Alert-level classification: preserve the original definition.
    tp = sum(any(s - w <= a <= e for s, e in eps) for a in alerts)

    # Episode-level matching: one alert can detect at most one episode.
    # Use maximum-cardinality matching to maximize detected episodes.
    episode_to_alert = {}

    def assign(alert_idx, visited):
        a = alerts[alert_idx]

        candidates = sorted(
            (
                j for j, (s, e) in enumerate(eps)
                if s - w <= a <= e
            ),
            key=lambda j: (eps[j][1], eps[j][0])
        )

        for j in candidates:
            if j in visited:
                continue

            visited.add(j)
            previous_alert = episode_to_alert.get(j)

            if previous_alert is None or assign(previous_alert, visited):
                episode_to_alert[j] = alert_idx
                return True

        return False

    for alert_idx in sorted(range(len(alerts)), key=lambda i: alerts[i]):
        assign(alert_idx, set())

    detected = len(episode_to_alert)

    # Preserve anticipation and margin calculation for the first episode.
    antic, margin = np.nan, np.nan
    if eps:
        s, e = eps[0]
        hit = [a for a in alerts if s - w <= a <= e]
        if hit:
            antic = s - hit[0]
            margin = t_react - hit[0]

    return dict(
        n_ep=len(eps),
        detected=detected,
        n_alerts=len(alerts),
        tp=tp,
        fa=len(alerts) - tp,
        antic=antic,
        margin=margin
    )


def ci95(x):
    x = np.asarray(x, float)
    x = x[~np.isnan(x)]
    if len(x) < 2:
        return (float(x.mean()) if len(x) else np.nan), np.nan
    h = stats.t.ppf(0.975, len(x) - 1) * x.std(ddof=1) / np.sqrt(len(x))
    return float(x.mean()), float(h)


def agg(sub):
    n_ep, det, na, tp = sub.n_ep.sum(), sub.detected.sum(), sub.n_alerts.sum(), sub.tp.sum()
    am, ah = ci95(sub.antic)
    mm, mh = ci95(sub.margin)
    return dict(episodes=int(n_ep), detected=int(det), alerts=int(na), tp=int(tp),
                false_alerts=int(sub.fa.sum()), antic_mean=am, antic_ci=ah,
                margin_mean=mm, margin_ci=mh)


def fmt(x, spec):
    return "  n/a" if x is None or (isinstance(x, float) and np.isnan(x)) else format(x, spec)
