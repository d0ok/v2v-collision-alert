"""Moteur de risque : TTC -> niveau (0 normal, 1 vigilance, 2 alerte).

Le moteur ne connait pas la source des donnees : il recoit un TTC (ou None).
Ce sera la meme classe pour la reference locale (A) et le systeme V2V (B).
"""
import math

NORMAL, VIGILANCE, ALERT = 0, 1, 2
NAMES = {NORMAL: "normal", VIGILANCE: "vigilance", ALERT: "alerte"}


class RiskEngine:
    def __init__(self, ttc_vigilance, ttc_alert, min_consecutive=3):
        self.t_vig, self.t_alert, self.n = ttc_vigilance, ttc_alert, min_consecutive
        self.level = NORMAL          # niveau actuellement affiche
        self._cand, self._count = NORMAL, 0

    def raw_level(self, ttc, eebl=False):
        if eebl:                       # freinage d'urgence signale devant (EEBL)
            return ALERT
        if ttc is None or (isinstance(ttc, float) and math.isnan(ttc)):
            return NORMAL
        if ttc < self.t_alert:
            return ALERT
        if ttc < self.t_vig:
            return VIGILANCE
        return NORMAL

    def update(self, ttc, eebl=False):
        """Appeler a chaque pas. Un changement de niveau exige n pas consecutifs
        (anti-scintillement). Retourne le niveau affiche."""
        raw = self.raw_level(ttc, eebl)
        if raw == self._cand:
            self._count += 1
        else:
            self._cand, self._count = raw, 1
        if self._cand != self.level and self._count >= self.n:
            self.level = self._cand
        return self.level


def ttc_predictive(gap, v_f, v_l, a_l, min_ego_speed=0.0):
    """TTC si le suiveur garde sa vitesse et si le leader garde son acceleration
    (le leader peut s'arreter avant l'impact). a_l > 0 est ignore (hypothese prudente).
    Retourne math.inf s'il n'y a pas de collision prevue.
    Si le suiveur roule a moins de `min_ego_speed` (m/s), il n'y a pas de rapprochement possible :
    TTC invalide (cahier des charges 7.1). Evite les faux TTC = 0 quand deux vehicules arretes
    sont tres proches et que le bruit de position fait croire a un ecart <= 0."""
    if v_f < min_ego_speed:
        return math.inf
    if gap <= 0:
        return 0.0
    a = min(a_l, 0.0)
    closing = v_f - v_l
    if a > -0.05:                                  # leader a vitesse ~constante
        return gap / closing if closing > 0 else math.inf
    if v_l <= 0:                                   # leader deja arrete
        return gap / v_f if v_f > 0 else math.inf
    t_stop = v_l / -a
    t = (-closing + math.sqrt(closing ** 2 + 2 * -a * gap)) / -a
    if t <= t_stop:
        return t
    gap_stop = gap - closing * t_stop + 0.5 * a * t_stop ** 2
    return t_stop + gap_stop / v_f if v_f > 0 else math.inf
