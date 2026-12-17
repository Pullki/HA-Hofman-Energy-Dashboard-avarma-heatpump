"""EEV-Regler für Hofman/Avarma Wärmepumpen (EEV A über Testblock 0x1A00)."""

from __future__ import annotations

import logging
import time
from typing import TYPE_CHECKING, Any

from homeassistant.core import HomeAssistant

if TYPE_CHECKING:
    from .coordinator import AvarmaCoordinator

_LOGGER = logging.getLogger(__name__)

# Register (Testblock 0x1A00)
REG_EEV_HAND = 6662   # 0x1A00 + 6: Handbetrieb Freigabe (0/1)
REG_EEV_SOLL = 6663   # 0x1A00 + 7: Manueller Öffnungsgrad (0-500 P)

# Konstanten aus dem YAML-Regler
POS_MIN = 90          # kleinste erlaubte Position (nicht unter P64)
POS_MAX = 200         # größte erlaubte Position
KORR_MIN = -30        # untere Grenze der gelernten Korrektur
KORR_MAX = 60         # obere Grenze der gelernten Korrektur
HZ_MIN = 25           # Regelung erst ab dieser Verdichterfrequenz
ANLAUF_MIN = 5.0      # Minuten Wartezeit nach Verdichterstart und Abtauende
HEISSGAS_MAX = 90.0   # °C, darüber wird das EEV geöffnet
KP = 1.5              # Schritte je K Regelabweichung und Minute
MAX_SCHRITT = 4       # max. Korrekturschritt je Minute
TOTBAND = 0.7         # K Totband um die Ziel-Unterkühlung
SH_HYST = 0.3         # K: Öffnen erst bei Überhitzung >= Minimum + Hysterese
RATE_AUF = 3          # max. Öffnen je Minute (Schritte)
RATE_ZU = 10          # max. Schließen je Minute (Schritte)
TREND_HOLD = 0.3      # K/min: Korrektur pausiert, wenn SC Richtung Ziel läuft
HZ_FALL = 8.0         # Hz/min: fällt Frequenz schneller, Korrektur einfrieren
SC_SCHUTZ_MAX = 8.0   # K: Überhitzungsschutz sperrt Öffnen nur unterhalb dieser SC
SCHREIB_SCHWELLE = 2  # Sollwert nur schreiben bei Änderung >= 2 Schritte
SC_HZ_SPREIZUNG = 1.0 # K: ±1,0 K Anpassung zwischen Teillast (35 Hz) und Volllast (80 Hz); 0.0 = fest
WATCHDOG_DIFF = 45    # P: Abweichung für Watchdog
WATCHDOG_S = 600      # s: 10 Minuten Abweichung -> Abschaltung

# (Feldname, Anzeigename, Min, Max, Schritt, Einheit, Icon, Default)
EEV_NUMBERS: list[tuple[str, str, float, float, float, str, str, float]] = [
    ("ff_30", "EEV Vorsteuerung bei 30 Hz", 90, 200, 1, "P", "mdi:valve", 0),
    ("ff_40", "EEV Vorsteuerung bei 40 Hz", 90, 200, 1, "P", "mdi:valve", 0),
    ("ff_50", "EEV Vorsteuerung bei 50 Hz", 90, 200, 1, "P", "mdi:valve", 0),
    ("ff_60", "EEV Vorsteuerung bei 60 Hz", 90, 200, 1, "P", "mdi:valve", 0),
    ("ff_80", "EEV Vorsteuerung bei 80 Hz", 90, 200, 1, "P", "mdi:valve", 0),
    ("ziel_unterkuehlung", "EEV Ziel-Unterkühlung", 0, 15, 0.1, "K", "mdi:thermometer-lines", 0),
    ("sh_min", "EEV Überhitzung Minimum (Schutz)", 0, 3, 0.1, "K", "mdi:shield-alert-outline", 0),
    ("sc_hz_spreizung", "EEV Unterkühlung Frequenz-Spreizung", 0, 3, 0.1, "K", "mdi:arrow-expand-horizontal", 0.0),
]


def get_eev_state(c: AvarmaCoordinator) -> dict[str, Any]:
    """Liefert das persistente EEV-Regler-Dictionary aus coordinator.acc."""
    st = c.acc.setdefault("eev_reg", {})
    st.setdefault("on", False)
    for key, *_rest, default in EEV_NUMBERS:
        st.setdefault(key, default)
    st.setdefault("korr", 0)
    st.setdefault("sc_alt", -99.0)
    st.setdefault("hz_alt", -99.0)
    st.setdefault("abtau_ende_ts", 0.0)
    return st
class EEVRegler:
    """Kapselt die Regel- und Schutzlogik für das EEV-Ventil."""

    def __init__(self, c: AvarmaCoordinator) -> None:
        self.c = c
        self._last_takt: float = 0.0
        self._komp_start_ts: float | None = None
        self._abt_alt: bool = False
        self._wd_start: float | None = None
        self.status: str = "Maschinen-Automatik: Initialisierung"

    def reset_trends(self) -> None:
        """Setzt die gespeicherten Trendwerte nach einem Neustart zurück."""
        st = get_eev_state(self.c)
        st["sc_alt"] = -99.0
        st["hz_alt"] = -99.0

    def _interp_ff(self, hz: float, st: dict[str, Any]) -> float:
        pts = [
            (30.0, float(st["ff_30"])),
            (40.0, float(st["ff_40"])),
            (50.0, float(st["ff_50"])),
            (60.0, float(st["ff_60"])),
            (80.0, float(st["ff_80"])),
        ]
        if hz <= pts[0][0]:
            return round(pts[0][1], 1)
        if hz >= pts[-1][0]:
            return round(pts[-1][1], 1)
        for i in range(len(pts) - 1):
            x0, y0 = pts[i]
            x1, y1 = pts[i + 1]
            if x0 <= hz < x1:
                return round(y0 + (y1 - y0) * (hz - x0) / (x1 - x0), 1)
        return round(pts[-1][1], 1)

    def _ziel_sc(self, hz: float, basis: float, spreizung: float) -> float:
        """Passt die Ziel-Unterkühlung optional an die Verdichterfrequenz an."""
        if spreizung <= 0:
            return basis
        faktor = max(min((hz - 55.0) / 25.0, 1.0), -1.0)
        ziel = basis + faktor * spreizung
        return round(max(min(ziel, 14.0), 3.0), 2)


    
    async def async_step(self, ts: float, mono: float) -> None:
        """Wird bei jedem Coordinator-Update aufgerufen."""
        st = get_eev_state(self.c)

        # 1. Abtau-Ende & Kompressor-Anlauf verfolgen
        abt = bool((self.c.u(4354) or 0) & (1 << 4))
        if self._abt_alt and not abt:
            st["abtau_ende_ts"] = ts
        self._abt_alt = abt

        running = bool(self.c.compressor_running)
        if running:
            if self._komp_start_ts is None:
                self._komp_start_ts = mono
        else:
            self._komp_start_ts = None

        # 2. Watchdog prüfen (Abweichung > 45 P für 10 Min im Handbetrieb)
        hand_aktiv = self.c.u(REG_EEV_HAND) == 1
        ist = self.c.u(4376)
        soll = self.c.u(REG_EEV_SOLL)
        if hand_aktiv and ist is not None and soll is not None and abs(ist - soll) > WATCHDOG_DIFF:
            if self._wd_start is None:
                self._wd_start = mono
            elif mono - self._wd_start >= WATCHDOG_S:
                _LOGGER.warning("EEV-Watchdog ausgelöst: Abweichung %s P > %s P", abs(ist - soll), WATCHDOG_DIFF)
                st["on"] = False
                self.status = "Maschinen-Automatik: Watchdog ausgelöst"
                await self.c.async_write(REG_EEV_HAND, 0, wer="EEV-Watchdog")
                self._wd_start = None
                return
        else:
            self._wd_start = None

        # 3. Messwerte & Parameter prüfen
        hz = self.c.u(4373)
        td, ts_gas, ty, tl, th = (self.c._t10(r) for r in (4359, 4361, 4364, 4385, 4386))
        sc = None if (th is None or ty is None) else round(th - ty, 2)
        sh = None if (ts_gas is None or tl is None) else round(ts_gas - tl, 2)
        hg = td

        p30, p40, p50, p60, p80 = (float(st[k]) for k in ("ff_30", "ff_40", "ff_50", "ff_60", "ff_80"))
        punkte_ok = POS_MIN <= p30 <= p40 <= p50 <= p60 <= p80 <= POS_MAX
        sc_basis = float(st["ziel_unterkuehlung"])
        sc_spreizung = float(st.get("sc_hz_spreizung", 0.0))
        sc_soll = self._ziel_sc(float(hz), sc_basis, sc_spreizung) if hz is not None else sc_basis
        sh_min = float(st["sh_min"])

        stoerung = bool(self.c.fault_list())
        oel = bool((self.c.u(4609) or 0) & 1)
        laeuft_min = (mono - self._komp_start_ts) / 60.0 if self._komp_start_ts else 0.0
        abtau_min = (ts - float(st["abtau_ende_ts"])) / 60.0 if st["abtau_ende_ts"] else 9999.0

        # 4. Freigabe-Prüfung (sofortige Rückgabe an Maschine bei Bedingungsverletzung)
        if not st["on"]:
            grund = "Regler aus"
        elif not punkte_ok:
            grund = f"Stützpunkte unplausibel ({POS_MIN}-{POS_MAX} P)"
        elif not (3.0 <= sc_basis <= 14.0):
            grund = "Ziel-Unterkühlung außerhalb 3-14 K"
        elif sh_min < 0.5:
            grund = "Überhitzung-Minimum unter 0,5 K"
        elif None in (hz, sc, sh, hg, ist):
            grund = "Messwerte ungültig"
        elif not running:
            grund = "Verdichter aus"
        elif abt:
            grund = "Abtauung"
        elif stoerung:
            grund = "Störung"
        elif oel:
            grund = "Ölrückführung"
        elif hz < HZ_MIN:
            grund = "Frequenz zu niedrig"
        elif laeuft_min < ANLAUF_MIN:
            grund = "Anlaufphase"
        elif abtau_min < ANLAUF_MIN:
            grund = "Nach Abtauung"
        else:
            grund = "OK"

        if grund != "OK":
            self.status = f"Maschinen-Automatik: {grund}"
            if hand_aktiv:
                await self.c.async_write(REG_EEV_HAND, 0, wer="EEV-Regler")
            if mono - self._last_takt >= 60.0:
                self._last_takt = mono
                self.reset_trends()
            return

        # 5. Regelberechnung nur im 60-Sekunden-Takt ausführen
        if mono - self._last_takt < 60.0:
            return
        self._last_takt = mono

        ff = self._interp_ff(float(hz), st)
        korr = int(st["korr"])
        sc_alt = float(st["sc_alt"])
        hz_alt = float(st["hz_alt"])
        sc_trend = 0.0 if sc_alt < -50.0 else (sc - sc_alt)
        hz_trend = 0.0 if hz_alt < -50.0 else (float(hz) - hz_alt)
        err = sc - sc_soll

        if hg > HEISSGAS_MAX:
            dkorr_roh = MAX_SCHRITT
        elif err > TOTBAND and (sh >= sh_min + SH_HYST or sc >= SC_SCHUTZ_MAX) and sc_trend > -TREND_HOLD:
            dkorr_roh = min(max(int(round((err - TOTBAND) * KP)), 1), MAX_SCHRITT)
        elif err < -TOTBAND and sc_trend < TREND_HOLD:
            dkorr_roh = max(min(int(round((err + TOTBAND) * KP)), -1), -MAX_SCHRITT)
        else:
            dkorr_roh = 0

        blockiert = (dkorr_roh > 0 and ff + korr >= POS_MAX) or (dkorr_roh < 0 and ff + korr <= POS_MIN)
        dkorr = 0 if (blockiert or hz_trend < -HZ_FALL) else dkorr_roh
        korr_neu = max(min(korr + dkorr, KORR_MAX), KORR_MIN)

        ziel_alt = float(soll) if (hand_aktiv and soll is not None) else float(ist)
        ziel_soll = max(min(ff + korr_neu, POS_MAX), POS_MIN)
        max_plus = 0 if (sh < sh_min and sc < SC_SCHUTZ_MAX) else RATE_AUF
        ziel_neu = int(round(min(max(ziel_soll, ziel_alt - RATE_ZU), ziel_alt + max_plus)))

        # Übernahme ohne Sprung
        if not hand_aktiv:
            await self.c.async_write(REG_EEV_SOLL, int(round(ist)), wer="EEV-Regler")
            await self.c.async_write(REG_EEV_HAND, 1, wer="EEV-Regler")

        st["korr"] = korr_neu
        st["sc_alt"] = sc
        st["hz_alt"] = float(hz)

        if abs(ziel_neu - ziel_alt) >= SCHREIB_SCHWELLE:
            await self.c.async_write(REG_EEV_SOLL, ziel_neu, wer="EEV-Regler")

        if hz_trend < -HZ_FALL:
            self.status = "Regelt (Verdichter fährt herunter)"
        elif sh < sh_min and sc < SC_SCHUTZ_MAX:
            self.status = "Regelt (Öffnen gesperrt, Überhitzung)"
        elif hg > HEISSGAS_MAX:
            self.status = "Regelt (Schutz Heißgas)"
        else:
            self.status = "Regelt"
