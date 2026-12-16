"""Abfrage der Wärmepumpe, Zähler, Fehlerüberwachung und Code-Freigabe."""

from __future__ import annotations

import asyncio
from datetime import datetime, timedelta
import logging
import time
from typing import Any

from homeassistant.components import logbook, persistent_notification
from homeassistant.config_entries import ConfigEntry
from homeassistant.core import HomeAssistant, callback
from homeassistant.exceptions import HomeAssistantError
from homeassistant.helpers.event import async_call_later
from homeassistant.helpers.storage import Store
from homeassistant.helpers.update_coordinator import DataUpdateCoordinator, UpdateFailed
from homeassistant.util import dt as dt_util

from .const import (
    CONF_BATTERY_INVERT, CONF_MODELL, CONF_BATTERY_SENSOR, CONF_GRID_SENSOR, CONF_OUTDOOR_SENSOR, CONF_ROOM_SENSORS, CONF_WEATHER, CONF_NOTIFY, CONF_TECH_CODE, CONF_TECH_SWITCH, DOMAIN, DRV, ERR, ERR_INFO, FAULT_BITS, REG_DRV, REG_FAULTS, REG_FREQ,
    REG_HIST, REG_R290_ALARM, REG_R290_GRENZE, REG_R290_KONZ, REG_STARTS, REG_DEFROSTS, UNLOCK_MINUTES, USER_CODE, REG_ON, REG_MODE,
)
from .modbus import AvarmaModbus, ModbusError
from . import const as _const
from homeassistant.const import EVENT_HOMEASSISTANT_STOP
from .eev_regler import EEVRegler, REG_EEV_HAND, get_eev_state
from .params import P as PARAMS, addr

_LOGGER = logging.getLogger(__name__)

FAST_BLOCKS = [(4096, 12), (4352, 50), (4608, 28), (6662, 2)]
SLOW_BLOCKS = [  # (Intervall s, Blöcke)
    (900, [(8192, 60), (8252, 60), (8312, 29), (4864, 8)]),   # Parameter P00..P150, SG-Ready
    (300, [(5120, 60), (5180, 60), (5240, 60), (5300, 22)]),  # Energiezähler
    (600, [(6666, 1)]),                                       # Abtauung gesperrt
]
STORE_VERSION = 1
SAVE_INTERVAL = 300  # s
KOMP_DELAY_OFF = 45  # s, wie früher delay_off der Template-Binärsensors

# Zähler, die beim ersten Start aus dem Recorder (alte Utility-Meter) übernommen werden
ADDR_NAME = {addr(x[0]): f"P{x[0]:02d}" for x in PARAMS}
ADDR_NAME.update({_const.REG_CLOCK_DATE: "Uhr", _const.REG_CLOCK_TIME: "Uhr", _const.REG_MODE: "Betriebsart",
                  _const.REG_ON: "Ein/Aus", _const.REG_FAULT_RESET: "Fehler-Reset",
                  _const.REG_FORCE_DEFROST: "Zwangsabtauung"})

STARTS_PERIODS = {"heute": "day", "woche": "week", "monat": "month", "jahr": "year"}
ENERGY_ACC = {f"{src}_{p}": (src, p) for src in ("waerme", "strom") for p in ("week", "month", "year")}


def period_key(kind: str, now: datetime) -> str:
    if kind == "day":
        return now.date().isoformat()
    if kind == "week":
        y, w, _ = now.isocalendar()
        return f"{y}-W{w}"
    if kind == "month":
        return f"{now.year}-{now.month:02d}"
    return str(now.year)


KB_MITTEL_S = 300  # s: Zeit im Richtbereich wird am gleitenden 5-min-Mittel bewertet
HUB_PLUS = 15.0  # K: Temperaturhub gut bis (TOut − Außen) + HUB_PLUS
FUELL_N = 120  # Proben (je 1 min stabiler Betrieb) für die Füllmengen-Vermutung
FUELL_MIN = 30
FUELL_MAX_ALTER = 2 * 86400  # s; ältere Proben verfallen
EEV_FAST_OFFEN = 420  # von 480 Schritten
EEV_AUF_SCHRITTE = 30   # Ventil „reißt auf“: um so viele Schritte innerhalb von 150 s
PENDEL_FENSTER_S, PENDEL_MIN_N = 75 * 60, 4  # Ventil pendelt: so oft in diesem Fenster
SH_OK_UEBER = 1.0  # „zu viel“-Zeichen (Unterkühlung, Heißgas, TH − TOut) nur, wenn die Überhitzung höchstens 1 K über Soll liegt
DROSSEL_SH = 3.0   # Unterkühlung > 10 K + Überhitzung > Soll + 3 K + Ventil meist auf P64 → „Ventil drosselt“
EEV_MITTE_UEBER_P64 = 28  # Füllmengen-Grafik: Mitte der Ventil-Skala = P64 + 30 (Grenze „zu viel“ liegt bei P64 + 2)
SNAP_S = 180  # Abstand der Momentaufnahmen im Füllmengen-Verlauf
ZWANG_ABSTAND_S = 30 * 60      # Zwangsabtauung frühestens so lange nach dem Ende jeder Abtauung
ZWANG_MAX, ZWANG_FENSTER_S = 2, 3 * 3600  # höchstens 2 Zwangsabtauungen in 3 Stunden
ZWANG_WARTE_S = 4 * 60         # so lange auf den Beginn der Abtauung warten, sonst „nicht gestartet“
RAUM_STILL_S = 4 * 3600  # Raumfühler gilt als ausgefallen, wenn er so lange nichts gemeldet hat (manche melden nur bei Änderung: 3 h Lücke gesehen)
RAUM_MELDEN_S = 15 * 60  # erst melden, wenn der Ausfall so lange dauert
HZ_RUHIG_S, HZ_RUHIG_SPANNE = 600, 4  # Füllmengen-Proben nur, wenn die Frequenz 10 min lang höchstens 4 Hz schwankt
VOR_ABTAU_S = 30 * 60  # Ventil-Proben so lange vor einem Abtau-Beginn zählen nicht für „EEV am Anschlag/offen“


def s16(v: int | None) -> int | None:
    if v is None:
        return None
    return v - 0x10000 if v & 0x8000 else v


VL_GRUEN_UNTER = 3.0  # Regelbereich Vorlauf: Soll − 3 K … Soll + 1 K (gemessen an einer 9 kW mit Heizkörpern, Dez. 2026)
VL_GRUEN_UEBER = 1.0


def quellen_teilen(e: float, d_s: float, g: float | None, b: float, pv: float | None) -> tuple[float, float]:
    """Energie e in kWh über d_s Sekunden (bzw. Leistung in W mit d_s = 3_600_000) der WP auf Netz und Akku aufteilen (Rest = PV).

    g = Netzleistung des Hauses (W, + = Bezug), b = Akku (W, + = Laden), pv = PV-Leistung (W) oder None.
    Mit PV: anteilig – die WP bekommt Netz, Akku und PV im selben Verhältnis wie das ganze Haus
    (Hausverbrauch = Netz + PV − Akku-Laden). Ohne PV: Netz zuerst, dann Akku, Rest PV.
    """
    imp, dis = max(g or 0.0, 0.0), max(-b, 0.0)
    if pv is not None and g is not None:
        haus = g + max(pv, 0.0) - b
        if haus > 1:
            fg = min(imp / haus, 1.0)
            return e * fg, e * min(dis / haus, 1.0 - fg)
    gk = min(e, imp * d_s / 3_600_000)
    return gk, min(e - gk, dis * d_s / 3_600_000)


class AvarmaCoordinator(DataUpdateCoordinator[dict[int, int]]):
    """Liest alle Register und hält abgeleitete Zustände."""

    def __init__(self, hass: HomeAssistant, entry: ConfigEntry, client: AvarmaModbus, scan: int) -> None:
        super().__init__(hass, _LOGGER, name=DOMAIN, update_interval=timedelta(seconds=scan), config_entry=entry)
        self.entry = entry
        self.client = client
        self.regs: dict[int, int] = {}
        self._slow_due = [0.0] * len(SLOW_BLOCKS)
        self._store = Store(hass, STORE_VERSION, f"{DOMAIN}.{entry.entry_id}")
        self.acc: dict[str, Any] = {}
        self.want_ids: dict[str, str] = {}
        self.uz_info: dict[str, Any] = {}  # Status der Übergangszeit (für Sensoren)
        self._uz_einst: dict[str, Any] = {}  # Einstellungen der Übergangszeit, deren Protokoll noch aussteht
        self._uz_einst_cb = None
        self.rg_info: dict[str, Any] = {}  # Status der eigenen Regelung (für Sensoren)  # unique_id -> gewünschte Entity-ID (siehe AvarmaEntity.pin)
        self.eev_regler = EEVRegler(self)
        entry.async_on_unload(
            hass.bus.async_listen_once(EVENT_HOMEASSISTANT_STOP, self._async_eev_shutdown)
        )
        self._last_ts: float | None = None
        self._last_nonzero = 0.0
        self.faults: list[str] | None = None
        self._r290_was = False
        self.unlock_user_until = 0.0
        self.unlock_tech_until = 0.0
        self._unlock_cb = None
        self._gbuf: list[tuple] = []  # (dt s, Kompressor an, Netz W (+ = Bezug), Akku W (+ = Laden), PV W oder None)
        self._g_ts: float | None = None
        self._ui_ts: float | None = None
        self._th_ts: float | None = None
        self._abw_ts: float | None = None  # letzte Abfrage für den Abtau-Wärmeentzug
        self._hz_ts: float | None = None  # letzte Abfrage für die Heizstab-Zählung
        self._hz_abtau_alt = False
        self._kk_run = None  # monotonic: Kompressor läuft seit
        self._kk_stabil = False  # ruhiger Betrieb (siehe _track_fuellung)
        self._kk_abt_alt = False
        self._kk_hz: list[tuple[float, int]] = []  # Kompressor-Hz der letzten 10 min (Proben nur bei ruhiger Frequenz)
        self._kb_ts: float | None = None  # letzte Abfrage für die Zeit im Richtbereich
        self._kb_lauf: dict[str, list] = {}  # je Kennwert: [Zustand, Beginn ts] der laufenden Abweichung
        self._kb_mittel: dict[str, list] = {}  # je Kennwert: (ts, Wert) der letzten 5 min
        self._kk_stoer = 0.0  # monotonic: zuletzt Abtauen/Ölrückführung/Kühlen
        self._saved_at = 0.0

    async def _async_eev_shutdown(self, _event: Any) -> None:
        if self.u(REG_EEV_HAND) == 1:
            self.eev_regler.status = "Maschinen-Automatik: HA Neustart"
            await self.async_write(REG_EEV_HAND, 0, wer="EEV-Regler")

    # ------------------------------------------------------------ Register
    def u(self, addr: int) -> int | None:
        return self.regs.get(addr)

    def s(self, addr: int) -> int | None:
        return s16(self.regs.get(addr))

    async def _read_blocks(self, blocks) -> None:
        for start, count in blocks:
            vals = await self.client.read_holding(start, count)
            for i, v in enumerate(vals):
                self.regs[start + i] = v

    async def _async_update_data(self) -> dict[int, int]:
        try:
            try:
                await self._read_blocks(FAST_BLOCKS)
            except ModbusError:
                await self._read_blocks(FAST_BLOCKS)  # ein zweiter Versuch
        except ModbusError as err:
            raise UpdateFailed(str(err)) from err
        mono = time.monotonic()
        for i, (interval, blocks) in enumerate(SLOW_BLOCKS):
            if mono >= self._slow_due[i]:
                try:
                    await self._read_blocks(blocks)
                    self._slow_due[i] = mono + interval
                except ModbusError as err:
                    _LOGGER.debug("Langsamer Block %s: %s", blocks[0], err)
                    self._slow_due[i] = mono + 30
        self._update_derived()
        await self.eev_regler.async_step(time.time(), mono)
        return self.regs

    async def async_write(self, addr: int, value: int, reread: tuple[int, int] | None = None, wer: str = "Hand") -> None:
        try:
            await self.client.write_register(addr, value)
            self.zaehle_schreiben(addr, wer)
            start, count = reread or (addr, 1)
            await asyncio.sleep(1)
            vals = await self.client.read_holding(start, count)
            for i, v in enumerate(vals):
                self.regs[start + i] = v
        except ModbusError as err:
            raise HomeAssistantError(f"Wärmepumpe: Schreiben fehlgeschlagen ({err})") from err
        self.async_update_listeners()

    # ------------------------------------------------------------ Schreibvorgänge
    def zaehle_schreiben(self, reg: int, wer: str = "Hand") -> None:
        """Jeden Schreibvorgang in die WP zählen (gesamt, heute, je Parameter und Herkunft, 60 Tage Verlauf)."""
        s = self._schreib_tag()
        name = ADDR_NAME.get(reg, f"Reg {reg}")
        s["gesamt"] = s.get("gesamt", 0) + 1
        s["heute"] = s.get("heute", 0) + 1
        s["heute_p"][name] = s["heute_p"].get(name, 0) + 1
        s["heute_wer"][wer] = s["heute_wer"].get(wer, 0) + 1
        self._store.async_delay_save(lambda: self.acc, 5)

    def _schreib_tag(self) -> dict:
        s = self.acc.setdefault("schreib", {"gesamt": 0, "seit": dt_util.now().strftime("%d.%m.%Y")})
        tag = period_key("day", dt_util.now())
        if s.get("tag") != tag:
            if s.get("tag"):
                hist = s.setdefault("hist", [])
                hist.append({"datum": s["tag"][8:10] + "." + s["tag"][5:7] + ".", "n": s.get("heute", 0),
                             "p": s.get("heute_p", {}), "wer": s.get("heute_wer", {})})
                del hist[:-60]
            s.update(tag=tag, heute=0, heute_p={}, heute_wer={})
        return s

    def schreib_info(self) -> dict:
        s = self._schreib_tag()
        return {"seit": s.get("seit"), "gesamt": s.get("gesamt", 0), "je_parameter": dict(sorted(s["heute_p"].items())),
                "herkunft": s["heute_wer"], "verlauf": list(reversed(s.get("hist", [])[-14:]))}

    # ------------------------------------------------------------ Kompressor
    @property
    def compressor_running(self) -> bool | None:
        f = self.u(REG_FREQ)
        if f is None:
            return None
        return f > 0 or (time.monotonic() - self._last_nonzero) < KOMP_DELAY_OFF

    # ------------------------------------------------------------ Energie
    def _esum(self, start: int, count: int) -> float | None:
        vals = [self.regs.get(start + i) for i in range(count)]
        if any(v is None for v in vals):
            return None
        return round(sum(s16(v) for v in vals) / 10, 1)

    def energy_today(self, kind: str, wp: bool = False) -> float | None:
        """Energie heute in kWh – aus dem gewählten eigenen Zähler (Optionen), sonst bzw. mit wp=True von der WP."""
        if not wp and self.ext(kind):
            return self._ext_val(kind, "heute")
        v = self._esum(5120 if kind == "waerme" else 5254 if kind == "strom" else 5187, 24)
        return None if v is None else round(v * self._ef(kind), 2)

    def _ef(self, kind: str) -> float:
        """Faktor für die Energiezähler der WP: nur Strom – 3-phasige Modelle (strom_faktor) und eigene Spannung (je Tag fest)."""
        return self.strom_faktor_tag * self.spannung_tag_faktor if kind == "strom" else 1

    @property
    def strom_faktor_tag(self) -> float:
        """strom_faktor, aber je Tag fest: Ein Wechsel (Modell umgestellt, Phasenerkennung) gilt erst ab dem nächsten
        Tageszähler der WP – so springt „Strom heute“ nie (HA würde einen Rücksprung als Zählerreset doppelt zählen)."""
        t = self.acc.get("sf_tag")
        return t[1] if t else self.strom_faktor

    def _neuer_wp_tag(self, now: datetime, tag: str | None) -> bool:
        """Neuer Tag und der Tageszähler der WP ist schon zurückgesetzt (≈ 00:15; spätestens ab 01:00)."""
        if tag == period_key("day", now):
            return False
        roh = self._esum(5254, 24)
        return now.hour >= 1 or (roh is not None and roh < 0.05 and now.minute >= 5)

    def _track_strom_faktor(self, now: datetime) -> None:
        t = self.acc.get("sf_tag")
        if t is None:
            self.acc["sf_tag"] = [period_key("day", now), self.strom_faktor]  # erster Start: gilt sofort
        elif self._neuer_wp_tag(now, t[0]):
            if t[1] != self.strom_faktor:
                _LOGGER.info("Stromzähler-Faktor der WP ab heute %s (vorher %s)", self.strom_faktor, t[1])
            self.acc["sf_tag"] = [period_key("day", now), self.strom_faktor]

    def energy_month_display(self, kind: str, wp: bool = False) -> float | None:
        if not wp and self.ext(kind):
            return self._ext_val(kind, "monat")
        # Die Tageswerte der WP enthalten nur abgeschlossene Tage -> heute (Stundenwerte) addieren
        days, today = self._esum({"waerme": 5144, "strom": 5278, "ren": 5211}[kind], 31), self.energy_today(kind, True)
        return None if days is None or today is None else round(days * self._ef(kind) + today, 1)

    def _week_from_days(self, d0: int, now: datetime) -> float:
        """Summe der Tageswerte dieser Woche (nur Tage im laufenden Monat)."""
        first = max(1, now.day - now.weekday())
        done = sum(s16(self.regs.get(d0 + d - 1) or 0) for d in range(first, now.day)) / 10
        return round(done + (self.energy_today("ren") or 0), 1)

    def energy_year(self, kind: str, wp: bool = False) -> float | None:
        if not wp and self.ext(kind):
            return self._ext_val(kind, "jahr")
        m0, d0 = {"waerme": (5175, 5144), "strom": (5309, 5278), "ren": (5242, 5211)}[kind]
        months = [self.regs.get(m0 + i) for i in range(12)]
        days = self._esum(d0, 31)
        if any(v is None for v in months) or days is None:
            return None
        months = [s16(v) / 10 for v in months]
        cur = months[dt_util.now().month - 1]
        return round((sum(months) - cur + max(cur, days)) * self._ef(kind) + (self.energy_today(kind, True) or 0), 1)

    # ------------------------------------------------------------ Eigene Zähler (Strom, Wärmemenge)
    def ext_cfg(self, kind: str) -> dict[str, str | None] | None:
        """Gewählter eigener Zähler für "strom" oder "waerme" (Energie, Leistung, Strom in A), sonst None."""
        o = self.entry.options
        if kind == "strom":
            q, e, p, i = _const.CONF_STROM_QUELLE, _const.CONF_STROM_ZAEHLER, _const.CONF_STROM_LEISTUNG, _const.CONF_STROM_AMPERE
        elif kind == "waerme":
            q, e, p, i = _const.CONF_WAERME_QUELLE, _const.CONF_WAERME_ZAEHLER, _const.CONF_WAERME_LEISTUNG, None
        else:
            return None
        if o.get(q) != _const.QUELLE_EXT or not o.get(e):
            return None
        return {"e": o[e], "p": o.get(p) or None, "i": (o.get(i) or None) if i else None}

    @property
    def ampere_entity(self) -> str | None:
        """Entität für „Kompressor Strom“ im Dashboard: die gewählte, bei mehreren (Phasen) der Mittelwert-Sensor."""
        cfg = self.ext_cfg("strom")
        i = cfg["i"] if cfg else None
        if isinstance(i, list):
            if len(i) > 1:
                return "sensor.wp_strom_eigener_zahler"
            i = i[0] if i else None
        return i

    def ext(self, kind: str) -> bool:
        return self.ext_cfg(kind) is not None

    @property
    def vergleich(self) -> bool:
        return bool(self.entry.options.get(_const.CONF_VERGLEICH))

    def _ext_val(self, kind: str, field: str) -> float | None:
        x = (self.acc.get("x") or {}).get(kind) or {}
        v = x.get(field) if x.get("aktiv") else None
        return None if v is None else round(v, 2)

    def _ext_kwh(self, entity_id: str | list[str]) -> float | None:
        """Zählerstand in kWh; bei mehreren Entitäten (z. B. die drei Phasen eines Shelly 3EM) die Summe."""
        if isinstance(entity_id, list):
            vals = [self._ext_kwh(e) for e in entity_id]
            return None if not vals or None in vals else sum(vals)
        st = self.hass.states.get(entity_id)
        try:
            v = float(st.state)
        except (AttributeError, TypeError, ValueError):
            return None
        unit = st.attributes.get("unit_of_measurement")
        return v / 1000 if unit == "Wh" else v * 1000 if unit == "MWh" else v

    def _track_ext(self, now: datetime) -> None:
        """Eigene Zähler mitzählen: heute, Monat, Jahr (und je Monat für die Einsparungsseite).

        Beim Umstellen übernimmt der Zähler die Werte der WP bis jetzt (Tag, Monat, Jahr laufen so ohne Sprung weiter).
        Der Tag wechselt mit dem Tageszähler der WP (≈ 00:15), damit Wärme und Strom immer zum selben Tag gehören;
        spätestens um 00:30.
        """
        xs = self.acc.setdefault("x", {})
        wp_sum = None
        a, b = self.energy_today("waerme", True), self.energy_today("strom", True)
        if a is not None and b is not None:
            wp_sum = a + b
        day = period_key("day", now)
        for kind in ("strom", "waerme"):
            cfg = self.ext_cfg(kind)
            x = xs.get(kind)
            if cfg is None:
                if x and x.get("aktiv"):
                    x["aktiv"] = False  # zurück zu den Werten der WP; beim nächsten Umstellen neu übernehmen
                continue
            v = self._ext_kwh(cfg["e"])
            if v is None:
                continue
            if not x or not x.get("aktiv") or x.get("entity") != cfg["e"]:
                h, m, y = (self.energy_today(kind, True), self.energy_month_display(kind, True),
                           self.energy_year(kind, True))
                if h is None or m is None or y is None:
                    continue  # erst wenn die WP-Zähler gelesen sind
                pk = "pfx" if kind == "strom" else "pwx"  # neuer Zähler: Abgleich (U × I bzw. Durchfluss × Spreizung) neu
                self.acc[f"{pk}_m"], self.acc[f"{pk}_ui"] = 0.0, 0.0
                xs[kind] = {"aktiv": True, "entity": cfg["e"], "last": v, "heute": h, "monat": m, "jahr": y,
                            "tag": day, "monat_key": day[:7], "jahr_key": day[:4], "wp_sum": wp_sum,
                            "seit": now.isoformat(timespec="minutes"), "monate": (x or {}).get("monate", {})}
                continue
            d = v - x["last"]
            x["last"] = v
            if 0 < d < 50:  # Zähler zurückgesetzt/getauscht oder Unsinn: nicht zählen
                x["heute"] = round(x["heute"] + d, 4)
                x["monat"] = round(x["monat"] + d, 4)
                x["jahr"] = round(x["jahr"] + d, 4)
                x.setdefault("monate", {})[x["monat_key"]] = round(x["monat"], 2)
                pk = "pfx" if kind == "strom" else "pwx"
                self.acc[f"{pk}_m"] = round(self.acc.get(f"{pk}_m", 0.0) + d, 4)
            if x["tag"] != day:
                wp_reset = wp_sum is not None and x.get("wp_sum") is not None and wp_sum < x["wp_sum"] - 0.05
                if wp_reset or now.hour > 0 or now.minute >= 30:
                    x["tag"], x["heute"] = day, 0.0
                    if x["monat_key"] != day[:7]:
                        x["monat_key"], x["monat"] = day[:7], 0.0
                    if x["jahr_key"] != day[:4]:
                        x["jahr_key"], x["jahr"] = day[:4], 0.0
                    for k in sorted(x.get("monate", {}))[:-36]:
                        del x["monate"][k]
            if wp_sum is not None:
                x["wp_sum"] = wp_sum

    # ------------------------------------------------------------ Fehler
    def fault_list(self) -> list[str] | None:
        if any(self.regs.get(a) is None for a in REG_FAULTS + REG_DRV[:1]):
            return None
        out = []
        for reg, bits in zip(REG_FAULTS, FAULT_BITS):
            r = self.regs[reg]
            for b, code in bits.items():
                if code is not None and r & (1 << b):
                    out.append(f"E{code:02d} {ERR.get(code, '')}".strip())
        r = self.regs[REG_DRV[0]]
        for b, t in DRV.items():
            if r & (1 << b):
                out.append(f"E20 Treiber: {t}")
        return out

    @staticmethod
    def fault_hints(faults: list[str]) -> dict[str, str]:
        """Bemerkung aus der Betriebsanleitung je Fehler (Schlüssel = Text aus fault_list/fault_history)."""
        out = {}
        for f in faults:
            m = f[1:3]
            if m.isdigit() and int(m) in ERR_INFO and not f.startswith("E20 Treiber"):
                out[f] = ERR_INFO[int(m)]
        return out

    def fault_history(self) -> list[str]:
        out = []
        for i in range(8):
            c = self.regs.get(REG_HIST + i) or 0
            if c > 0:
                out.append(f"E{c:02d} {ERR.get(c, 'unbekannt')}")
        return out

    # ------------------------------------------------------------ Speicher/Zähler
    async def async_load_store(self) -> None:
        data = await self._store.async_load()
        self.acc = data or {}

    def _save(self) -> None:
        """Höchstens alle 5 Minuten speichern.

        async_delay_save verschiebt den Termin bei jedem Aufruf neu; bei der Abfrage alle 10 s würde
        so erst beim Beenden von Home Assistant geschrieben (Stromausfall = Zähler seit Neustart weg).
        """
        now = time.monotonic()
        if now - self._saved_at >= SAVE_INTERVAL:
            self._saved_at = now
            self._store.async_delay_save(lambda: self.acc, 10)

    async def async_init_from_recorder(self, old: dict[str, float | None], starts_24h_ago: float | None) -> None:
        """Erster Start: Werte der bisherigen Utility-Meter/History-Stats übernehmen."""
        self.acc.setdefault("init_old", old)
        if starts_24h_ago is not None:
            self.acc.setdefault("samples", [[time.time() - 86400, starts_24h_ago]])

    def _update_derived(self) -> None:
        now = dt_util.now()
        ts = time.time()
        mono = time.monotonic()
        f = self.u(REG_FREQ) or 0
        if f > 0:
            self._last_nonzero = mono
        running = self.compressor_running
        acc = self.acc
        old = acc.get("init_old") or {}
        self._track_abtauung(ts)

        # Laufzeit heute (Sekunden)
        day = period_key("day", now)
        if acc.get("run_day") != day:
            acc["run_day"], acc["run_s"] = day, 0.0
            if "run_init" not in acc and old.get("laufzeit_heute") is not None:
                acc["run_s"] = float(old["laufzeit_heute"]) * 3600
            acc["run_init"] = True
        if running and self._last_ts is not None:
            acc["run_s"] += min(ts - self._last_ts, 120)
        self._last_ts = ts

        # Kompressor-Starts je Periode (Basis = Zählerstand zu Periodenbeginn)
        total = self.u(REG_STARTS)
        if total is not None:
            for name, kind in STARTS_PERIODS.items():
                key = period_key(kind, now)
                if acc.get(f"st_{name}_key") != key or total < acc.get(f"st_{name}_base", 0):
                    base = total
                    if f"st_{name}_key" not in acc and old.get(f"starts_{name}") is not None:
                        base = total - int(float(old[f"starts_{name}"]))
                    acc[f"st_{name}_key"], acc[f"st_{name}_base"] = key, base
            samples = acc.setdefault("samples", [])
            if not samples or ts - samples[-1][0] >= 300:
                samples.append([ts, total])
            while len(samples) > 2 and samples[1][0] <= ts - 86400:
                samples.pop(0)

        # Abtauungen heute und letzte 24 h. Abtauen ist kein Start, erscheint im Binärsensor „Kompressor läuft"
        # aber als Stopp, kurzer Lauf und Neustart – daher eigens zählen
        ab = self.u(REG_DEFROSTS)
        if ab is not None:
            key = period_key("day", now)
            if acc.get("ab_day_key") != key or ab < acc.get("ab_day_base", 0):
                acc["ab_day_key"], acc["ab_day_base"] = key, ab
            ab_s = acc.setdefault("ab_samples", [])
            if not ab_s or ts - ab_s[-1][0] >= 300:
                ab_s.append([ts, ab])
            while len(ab_s) > 2 and ab_s[1][0] <= ts - 86400:
                ab_s.pop(0)

        # Wärme/Strom Woche, Monat, Jahr (aus "heute", das täglich auf 0 springt)
        self._track_ext(now)
        self._track_spannung(now)
        self._track_strom_faktor(now)
        self._track_fuellung(ts, mono, running)
        self._track_bereiche(now, ts)
        self._track_abtau_waerme(now, ts)
        self._track_heizstab(now, ts)
        self._track_ww(now, ts)
        for kind in ("waerme", "strom", "ren"):
            src = self.energy_today(kind)
            if src is None:
                continue
            quelle = "x" if self.ext(kind) else "wp"
            if acc.get(f"e_{kind}_src", "wp") != quelle:  # Umstellen: kein Sprung in Woche/Monat/Jahr
                acc[f"e_{kind}_src"] = quelle
                acc.pop(f"e_{kind}_last", None)
            ef = round(self._ef(kind), 4) if quelle == "wp" else None
            if acc.get(f"e_{kind}_ef", ef) != ef:  # Faktor der WP-kWh geändert: neu ansetzen statt Sprung mitzählen
                acc.pop(f"e_{kind}_last", None)
            acc[f"e_{kind}_ef"] = ef
            last = acc.get(f"e_{kind}_last")
            delta = 0.0 if last is None else (src - last if src >= last else src)
            acc[f"e_{kind}_last"] = src
            for p in ("week", "month", "year"):
                k = f"{kind}_{p}"
                key = period_key(p, now)
                if acc.get(f"e_{k}_key") != key:
                    start = 0.0
                    if f"e_{k}_key" not in acc and old.get(k) is not None:
                        start = float(old[k])
                    elif f"e_{k}_key" not in acc and kind == "ren" and p == "week":
                        start = self._week_from_days(5211, now)
                    acc[f"e_{k}_key"], acc[f"e_{k}"] = key, start
                else:
                    acc[f"e_{k}"] = round(acc[f"e_{k}"] + delta, 2)
        wp_s = self._esum(5254, 24)  # Abgleich U × I immer mit dem Stromzähler der WP (roh, ohne Phasenfaktor)
        if wp_s is not None:
            pl = acc.get("pf_last", acc.get("e_strom_last") if acc.get("e_strom_src", "wp") == "wp" else None)
            if pl is not None:
                acc["pf_m"] = round(acc.get("pf_m", 0.0) + (wp_s - pl if wp_s >= pl else wp_s), 3)
            acc["pf_last"] = wp_s
        self._track_power_factor(ts)
        self._track_waerme_abgleich(ts)
        self._track_grid(now, ts, running)
        self._track_ledger(now)
        self._track_days(now)
        self._save()
        self._check_faults()

    # ------------------------------------------------------------ Elektrische Leistung
    def apparent_power(self) -> float | None:
        """Scheinleistung U × I in VA (Spannung nach Optionen, Strom 4379), bei 3-phasigen Modellen × Phasenfaktor."""
        u, i = self.spannung, self.u(4379)
        if u is None or i is None:
            return None
        return u * i / 10 * self.phasen_faktor

    # ------------------------------------------------------------ Spannung (WP, eigener Sensor, fester Wert)
    @property
    def spannung_quelle(self) -> str:
        return self.entry.options.get(_const.CONF_SPANNUNG_QUELLE, _const.SPANNUNG_WP)

    @property
    def spannung(self) -> float | None:
        """Spannung für U × I in V. Eigener Sensor nicht verfügbar → Wert der WP."""
        o, q = self.entry.options, self.spannung_quelle
        if q == _const.SPANNUNG_FEST:
            return float(o.get(_const.CONF_SPANNUNG_WERT) or _const.SPANNUNG_STANDARD)
        if q == _const.SPANNUNG_SENSOR:
            v = self.mittelwert(o.get(_const.CONF_SPANNUNG_SENSOR), 50)
            if v is not None:
                return v
        return self.u(4381)

    def mittelwert(self, entity_id: str | list[str] | None, mind: float = 0.0) -> float | None:
        """Mittelwert einer oder mehrerer Entitäten (z. B. Spannung oder Strom der drei Phasen); Werte ≤ mind
        (z. B. eine ausgefallene Phase mit 0 V) zählen nicht."""
        ids = entity_id if isinstance(entity_id, list) else [entity_id] if entity_id else []
        vals = []
        for e in ids:
            st = self.hass.states.get(e)
            try:
                v = float(st.state)
            except (AttributeError, TypeError, ValueError):
                continue
            if v > mind:
                vals.append(v)
        return round(sum(vals) / len(vals), 2) if vals else None

    @property
    def spannung_faktor(self) -> float:
        """Eigene Spannung ÷ Spannung der WP jetzt (1 bei „WP intern“)."""
        u, uw = self.spannung, self.u(4381)
        if self.spannung_quelle == _const.SPANNUNG_WP or not u or not uw:
            return 1
        return u / uw

    @property
    def spannung_tag_faktor(self) -> float:
        """Spannungskorrektur für die kWh der WP – je Tag fest (Mittel des Vortags), damit „heute“ nie zurückspringt.

        Annahme: Die WP zählt ihre kWh mit der eigenen (zu niedrigen) Spannung. Am ersten Tag nach dem Umstellen gilt 1.
        """
        if self.spannung_quelle == _const.SPANNUNG_WP:
            return 1
        return (self.acc.get("uk_tag") or [None, 1])[1]

    # ------------------------------------------------------------ Zeit im Richtbereich (Kältekreis)
    def kk_werte(self) -> dict[str, tuple[float | None, float, float]]:
        """Kennwerte der Kältekreis-Ampel mit Richtbereich (Wert, unten, oben) – wie in der Ampel-Karte."""
        td, ts_, ty, tl, th = (self._t10(r) for r in (4359, 4361, 4364, 4385, 4386))
        vl, rl, ta, eev, p64 = self._t10(4366), self._t10(4365), self._t10(4360), self.u(4376), self.u(addr(64))
        soll = self.ueberhitzung_soll()[0]
        vb = self.vorlauf_bereich()
        d = lambda a, b: None if a is None or b is None else round(a - b, 1)  # noqa: E731
        return {
            "ueberhitzung": (d(d(ts_, tl), soll), -1.0, 3.0),  # Abweichung vom Soll
            "unterkuehlung": (d(th, ty), 1.0, 10.0),
            "heissgas": (d(td, th), 6.0, 35.0),
            "eev": (None if eev is None or p64 is None else float(eev), (p64 or 0) + 3.0, 420.0),
            # Hub abhängig vom Temperaturunterschied Wasser – Luft: gut, wenn höchstens 15 K mehr als TOut − Außen
            "temphub": (d(th, tl), -1e9, (vl - ta + HUB_PLUS) if vl is not None and ta is not None else 1e9),
            "luft_verdampfung": (d(ta, tl), 3.0, 10.0),
            "kondensation_vorlauf": (d(th, vl), 0.0, 6.0),
            "spreizung": (d(vl, rl), 3.0, 7.0),
            # Vorlauf zum wirksamen Soll (Heizkurve/P02): Regelbereich Soll − 3 … + 1 K; Warmwasser zählt nicht
            "vorlauf": ((vb or {}).get("abweichung") if (vb or {}).get("art") == "heizen" else None,
                        -VL_GRUEN_UNTER, VL_GRUEN_UEBER),
        }

    def _track_bereiche(self, now: datetime, ts: float) -> None:
        """Je Tag und Kennwert: Sekunden im Richtbereich, darunter, darüber (nur ruhiger Betrieb), wie oft hinaus
        (ab 60 s) und die längste Abweichung. Die letzten 30 Tage bleiben als Verlauf."""
        last, self._kb_ts = self._kb_ts, ts
        kb = self.acc.setdefault("kk_bereich", {"tag": period_key("day", now), "werte": {}, "verlauf": []})
        tag = period_key("day", now)
        if kb["tag"] != tag:
            for k, (z, t0) in list(self._kb_lauf.items()):  # laufende Abweichung dem alten Tag zuschlagen
                self._kb_ende(kb["werte"].setdefault(k, {}), z, ts - t0)
            self._kb_lauf = {k: [z, ts] for k, (z, _) in self._kb_lauf.items()}
            if kb["werte"]:
                kb["verlauf"].append({"tag": kb["tag"], "werte": kb["werte"]})
                del kb["verlauf"][:-30]
            kb["tag"], kb["werte"] = tag, {}
        dt_s = 0 if last is None else ts - last
        if not self._kk_stabil or not 0 < dt_s <= 120:
            for k, (z, t0) in list(self._kb_lauf.items()):
                self._kb_ende(kb["werte"].setdefault(k, {}), z, ts - t0)
            self._kb_lauf, self._kb_mittel = {}, {}
            return
        werte = self.kk_werte()
        soll = self.ueberhitzung_soll()
        mittel = {}  # bewertet wird das Mittel der letzten 5 min – normales Pendeln des Ventils zählt so nicht als Abweichung
        for k, (v, _, _) in werte.items():
            q = self._kb_mittel.setdefault(k, [])
            if v is not None:
                q.append((ts, v))
            while q and q[0][0] < ts - KB_MITTEL_S:
                q.pop(0)
            mittel[k] = round(sum(x for _, x in q) / len(q), 2) if q and ts - q[0][0] >= 60 else None
        self.acc["kk_letzt"] = {"ts": round(ts), "soll": soll[0], "parameter": f"P{soll[1]}" if soll[1] else None,
                                "werte": {k: (round(v + soll[0], 1) if k == "ueberhitzung" and v is not None and soll[0] is not None else v)
                                          for k, (v, _, _) in werte.items()}}
        for k, (_, lo, hi) in werte.items():
            v = mittel.get(k)
            if v is None:
                continue
            z = "unter" if v < lo else "ueber" if v > hi else "im"
            w = kb["werte"].setdefault(k, {})
            w[z] = round(w.get(z, 0) + dt_s)
            lauf = self._kb_lauf.get(k)
            if lauf and lauf[0] != z:
                self._kb_ende(w, lauf[0], ts - lauf[1])
                lauf = None
            if lauf is None:
                self._kb_lauf[k] = [z, ts]

    @staticmethod
    def _kb_ende(w: dict, z: str, dauer: float) -> None:
        """Abweichung beendet: ab 60 s zählt sie als „einmal hinaus“, die längste wird gemerkt."""
        if z == "im" or dauer < 60:
            return
        w[f"n_{z}"] = w.get(f"n_{z}", 0) + 1
        w[f"max_{z}"] = max(w.get(f"max_{z}", 0), round(dauer))

    def kk_bereich(self) -> dict:
        """Heute je Kennwert (Minuten, Anteil, Anzahl, längste – laufende Abweichung eingerechnet) und Verlauf."""
        kb = self.acc.get("kk_bereich") or {}
        jetzt = time.time()

        def auf(werte, lauf=None):
            out = {}
            for k, w in werte.items():
                w = dict(w)
                if lauf and k in lauf and lauf[k][0] != "im":
                    z, dauer = lauf[k][0], jetzt - lauf[k][1]
                    if dauer >= 60:
                        w[f"n_{z}"] = w.get(f"n_{z}", 0) + 1
                        w[f"max_{z}"] = max(w.get(f"max_{z}", 0), round(dauer))
                ges = w.get("im", 0) + w.get("unter", 0) + w.get("ueber", 0)
                out[k] = {"min_gesamt": round(ges / 60), "im_prozent": round(100 * w.get("im", 0) / ges) if ges else None,
                          **{f"{z}_min": round(w.get(z, 0) / 60) for z in ("unter", "ueber")},
                          **{f"{z}_prozent": round(100 * w.get(z, 0) / ges) if ges else None for z in ("unter", "ueber")},
                          **{f"{z}_mal": w.get(f"n_{z}", 0) for z in ("unter", "ueber")},
                          **{f"{z}_laengste_min": round(w.get(f"max_{z}", 0) / 60) for z in ("unter", "ueber")}}
            return out
        heute = auf(kb.get("werte") or {}, self._kb_lauf if kb.get("tag") == period_key("day", dt_util.now()) else None)
        lz = self.acc.get("kk_letzt")
        buf = self.acc.get("kk_buf")
        if not lz and buf:  # noch keine Momentaufnahme: letzte Füllmengen-Probe (ohne Hub und Luft → TL)
            b, (soll, p) = buf[-1], self.ueberhitzung_soll()
            lz = {"ts": b[0], "soll": soll, "parameter": f"P{p}" if p else None,
                  "werte": {"ueberhitzung": None if soll is None else round(b[2] + soll, 1), "unterkuehlung": b[1], "heissgas": b[3],
                            "eev": b[4], "kondensation_vorlauf": b[5], "spreizung": b[6]}}
        zuletzt = None if not lz else {
            "zeit": dt_util.as_local(dt_util.utc_from_timestamp(lz["ts"])).strftime("%d.%m. %H:%M"),
            "soll": lz.get("soll"), "parameter": lz.get("parameter"), "werte": lz.get("werte")}
        return {"heute": heute, "zuletzt": zuletzt,
                "verlauf": [{"tag": v["tag"], "werte": auf(v["werte"])} for v in reversed(kb.get("verlauf") or [])]}

    # ------------------------------------------------------------ Wärmeentzug beim Abtauen
    @property
    def abtau_abziehen(self) -> bool:
        """Option: Wärmeentzug beim Abtauen für COP/JAZ von der Wärme abziehen (ehrliche Bilanz)."""
        return bool(self.entry.options.get(_const.CONF_ABTAU))

    def _track_abtau_waerme(self, now: datetime, ts: float) -> None:
        """Wärme, die das Heizwasser abgibt (Durchfluss × Spreizung < 0 – praktisch nur beim Abtauen), je Tag/Woche/
        Monat/Jahr zählen. Läuft immer mit, damit beim Einschalten der Option schon Werte da sind."""
        last, self._abw_ts = self._abw_ts, ts
        q, vl, rl = self.u(4368), self.s(4366), self.s(4365)
        if last is None or q is None or vl is None or rl is None or -32768 in (vl, rl):
            return
        dt_s = ts - last
        kw = (q / 10) * ((vl - rl) / 10) * 0.0698
        abw = self.acc.setdefault("abw", {"seit": now.strftime("%d.%m.%Y")})
        for p in ("day", "week", "month", "year"):
            key = period_key(p, now)
            if abw.get(p, [None])[0] != key:
                abw[p] = [key, 0.0]
        if kw >= 0 or not 0 < dt_s <= 120:
            return
        kwh = -kw * dt_s / 3600 * (self.waerme_abgleich or 1.0)
        for p in ("day", "week", "month", "year"):
            abw[p][1] = round(abw[p][1] + kwh, 4)

    # ------------------------------------------------------------ Vorlauf: wirksames Soll und Regelbereich
    def vorlauf_bereich(self) -> dict[str, Any] | None:
        """Wirksames Vorlauf-Soll und Farbbereiche für den Tacho.

        Soll: Warmwasser läuft → P04, Kühlen → P03, Heizen mit Heizkurve (P19 = 1) → OTC, sonst P02.
        Heizen: blau unter Soll − P06 (Einschaltpunkt), gelb bis Soll − 3 K (heizt auf), grün bis Soll + 1 K
        (Regelbereich), darüber rot. Kühlen spiegelbildlich. Warmwasser: keine Bewertung (Vorlauf lädt den Speicher).
        """
        betrieb, modus = self.u(4612), self.u(REG_MODE)
        hyst = self.u(addr(6))
        hyst = 5.0 if not hyst else hyst / 10
        if betrieb == 1:
            art, soll, quelle = "ww", self.u(addr(4)), "Warmwasser-Soll P04"
        elif betrieb == 4 or (betrieb not in (1, 2) and modus in (4, 5)):
            art, soll, quelle = "kuehlen", self.u(addr(3)), "Kühlen-Soll P03"
        elif self.u(addr(19)) == 1:
            otc = self.s(4389)
            art, soll, quelle = "heizen", None if otc is None else otc / 10, "Heizkurve (OTC)"
        else:
            art, soll, quelle = "heizen", self.u(addr(2)), "fester Vorlauf-Soll P02"
        if soll is None:
            return None
        soll = float(soll)
        u, o = VL_GRUEN_UNTER, VL_GRUEN_UEBER
        if art == "heizen":
            zonen = [[soll - hyst, "blau"], [soll - u, "gelb"], [soll + o, "gruen"], [None, "rot"]]
            lo, hi = soll - hyst - 5, soll + 8
        elif art == "kuehlen":
            zonen = [[soll - o, "blau"], [soll + u, "gruen"], [soll + hyst, "gelb"], [None, "rot"]]
            lo, hi = soll - 8, soll + hyst + 5
        else:
            zonen, lo, hi = [[None, "neutral"]], soll - 30, soll + 15
        ist = self.s(4366)
        ist = None if ist is None or ist == -32768 else ist / 10
        lage = None
        if ist is not None and art != "ww":
            lage = next(f for g, f in zonen if g is None or ist < g)
        return {"soll": round(soll, 1), "art": art, "quelle": quelle, "hysterese_p06": hyst, "ist": ist,
                "abweichung": None if ist is None else round(ist - soll, 1), "lage": lage,
                "zonen": [[None if g is None else round(g, 1), f] for g, f in zonen],
                "skala": [round(lo), round(hi)], "gruen": [round(soll - (u if art == "heizen" else o), 1),
                                                           round(soll + (o if art == "heizen" else u), 1)] if art != "ww" else None}

    # ------------------------------------------------------------ Heizstäbe E1/E2
    def heizstab_an(self, n: int) -> bool | None:
        """Ausgang Heizstab E1/E2 (Register 4355). E1: Bit 6 (Anforderung beim Heizen/WW) oder Bit 12 – das schaltet
        die Klemmen E1 (25/26) bei jeder Abtauung, an einer 9 kW nachgemessen (nicht im Modbus-Protokoll)."""
        v = self.u(_const.REG_OUTPUTS)
        if v is None:
            return None
        return bool(v & (1 << 6 | 1 << 12)) if n == 1 else bool(v & (1 << 7))

    def heizstab_kw(self, n: int) -> float:
        """Leistung, mit der die WP den Heizstab in ihren Stromzähler einrechnet: P118 (E1) / P119 (E2),
        nur wenn P116 = 1 (sonst rechnet die WP ihn nicht ein) – 0, solange nichts eingetragen ist."""
        if self.u(addr(116)) != 1:
            return 0.0
        v = self.u(addr(117 + n))
        return 0.0 if not v else v / 10

    # ------------------------------------------------------------ Warmwasser
    @property
    def ww_laedt(self) -> bool | None:
        """Lädt die WP gerade den Speicher? Betrieb laut WP „Warmwasser“ (4612 = 1) oder Ventil G1 (Warmwasser) offen."""
        b, aus = self.u(4612), self.u(_const.REG_OUTPUTS)
        if b is None and aus is None:
            return None
        return b == 1 or bool((aus or 0) & (1 << 8))

    def _track_ww(self, now: datetime, ts: float) -> None:
        """Je Tag: Ladungen (Anzahl, Minuten, davon mit Heizstab E1) und Ende der letzten Legionellenschaltung."""
        if self.u(addr(63)) != 1:
            return
        last, self._ww_ts = getattr(self, "_ww_ts", None), ts
        w = self.acc.setdefault("ww", {})
        tag = period_key("day", now)
        if w.get("tag") != tag:
            w.update(tag=tag, ladungen=0, minuten=0.0, e1_minuten=0.0)
        laedt = bool(self.ww_laedt)
        if laedt and not getattr(self, "_ww_alt", False):
            w["ladungen"] = w.get("ladungen", 0) + 1
            w["letzte_ladung"] = round(ts)
        self._ww_alt = laedt
        leg = bool((self.u(_const.REG_STATUS) or 0) & (1 << 8))
        if getattr(self, "_leg_alt", False) and not leg:
            w["letzte_legionellen"] = round(ts)
        self._leg_alt = leg
        if laedt and last is not None and 0 < ts - last <= 120:
            w["minuten"] = round(w.get("minuten", 0.0) + (ts - last) / 60, 3)
            if self.heizstab_an(1):
                w["e1_minuten"] = round(w.get("e1_minuten", 0.0) + (ts - last) / 60, 3)

    def ww_info(self) -> tuple[str, dict]:
        """Zustand und Werte für den Reiter „Warmwasser“ (nur bei P63 = 1 sinnvoll)."""
        from . import zeitprogramm as Z

        p = lambda n, f=1: None if self.s(addr(n)) is None else round(self.s(addr(n)) * f, 1)  # noqa: E731
        t = self.s(4367)
        tdhw = None if t is None or t == -32768 else round(t / 10, 1)
        soll, hyst = p(4), p(7, 0.1)
        ab = None if soll is None or hyst is None else round(soll - hyst, 1)
        leg = bool((self.u(_const.REG_STATUS) or 0) & (1 << 8))
        laedt = bool(self.ww_laedt)
        modus = self.u(REG_MODE)
        hhmm = lambda ts_: None if not ts_ else dt_util.as_local(dt_util.utc_from_timestamp(ts_)).strftime("%d.%m. %H:%M")  # noqa: E731
        # Warmwasser-Zeiten laut Zeitprogramm
        ein = [e for e in self.zp.get("eintraege", []) if e["aktiv"]] if self.zp.get("aktiv") else []
        fenster = [Z.text(e) for e in ein if e["aktion"] in Z.MIT_WW or e["aktion"] in Z.OHNE_WW]
        frei_ab = None
        if ein and modus not in (1, 3):
            n = next(((t_, e) for t_, e in Z.faellig(ein, dt_util.now(), dt_util.now() + timedelta(days=8)) if e["aktion"] in Z.MIT_WW), None)
            if n:
                d = (n[0].date() - dt_util.now().date()).days
                frei_ab = ("heute" if d == 0 else "morgen" if d == 1 else Z.TAGE[n[0].weekday()]) + " " + n[0].strftime("%H:%M")
        if self.u(addr(63)) != 1:
            st = "aus"
        elif self.u(REG_ON) == 0:
            st = "wp_aus"
        elif leg:
            st = "legionellen"
        elif laedt:
            st = "laedt"
        elif modus not in (1, 3):
            st = "gesperrt"
        elif tdhw is not None and ab is not None and tdhw <= ab:
            st = "wartet"
        else:
            st = "warm"
        w = self.acc.get("ww") or {}
        heute = w.get("tag") == period_key("day", dt_util.now())
        TEXT = {"aus": "kein Speicher (P63 = 0)", "wp_aus": "Wärmepumpe aus", "legionellen": "Legionellenschaltung läuft", "laedt": "lädt",
                "gesperrt": "gesperrt", "wartet": "wartet auf die Wärmepumpe", "warm": "Speicher warm"}
        zust = (f"{tdhw:.1f} °C · ".replace(".", ",") if tdhw is not None else "") + TEXT[st]
        return zust, {
            "status": st, "tdhw": tdhw, "soll": soll, "hysterese": hyst, "laedt_ab": ab, "laedt": laedt, "legionellen_aktiv": leg,
            "ventil_ww": bool((self.u(_const.REG_OUTPUTS) or 0) & (1 << 8)), "e1_an": self.heizstab_an(1),
            "kompressor": self.compressor_running, "vorlauf": None if self.s(4366) is None else self.s(4366) / 10,
            "ruecklauf": None if self.s(4365) is None else self.s(4365) / 10, "pumpe": bool((self.u(_const.REG_OUTPUTS) or 0) & (1 << 3)),
            "betriebsart": _const.MODES.get(modus), "frei_ab": frei_ab, "fenster": fenster,
            "ladungen_heute": w.get("ladungen", 0) if heute else 0, "minuten_heute": round(w.get("minuten", 0)) if heute else 0,
            "e1_minuten_heute": round(w.get("e1_minuten", 0)) if heute else 0, "letzte_ladung": hhmm(w.get("letzte_ladung")),
            "letzte_legionellen": hhmm(w.get("letzte_legionellen")),
            "legionellen": {"modus": p(14), "intervall_tage": p(10), "startstunde": p(11), "dauer_min": p(12), "temperatur": p(13, 0.1)},
            "warnungen": self.zp_info().get("warnungen", []), "e_heizung_ww_unter": p(23, 0.1),
        }

    def _track_heizstab(self, now: datetime, ts: float) -> None:
        """Laufzeit (min) und Energie (kWh = Laufzeit × P118/P119) der Heizstäbe je Tag/Monat/Jahr. Die WP rechnet
        diese Energie mit P116 = 1 selbst in ihren Stromzähler ein – darum geht sie nicht in den Abgleich U × I."""
        last, self._hz_ts = self._hz_ts, ts
        hz = self.acc.setdefault("hz", {"seit": now.strftime("%d.%m.%Y")})
        for p in ("day", "month", "year"):
            key = period_key(p, now)
            if hz.get(p, [None])[0] != key:
                hz[p] = [key, 0.0, 0.0, 0.0, 0]  # Schlüssel, kWh, min E1, min E2, Starts E1 beim Abtauen
        v = self.u(_const.REG_OUTPUTS)
        if v is None:
            return
        e1_abtau = bool(v & 1 << 12)
        if e1_abtau and not self._hz_abtau_alt:
            for p in ("day", "month", "year"):
                hz[p][4] += 1
        self._hz_abtau_alt = e1_abtau
        if last is None or not 0 < ts - last <= 120:
            return
        h = (ts - last) / 3600
        kwh = 0.0
        for n, i in ((1, 2), (2, 3)):
            if self.heizstab_an(n):
                kwh += self.heizstab_kw(n) * h
                for p in ("day", "month", "year"):
                    hz[p][i] = round(hz[p][i] + h * 60, 5)
        if kwh:
            for p in ("day", "month", "year"):
                hz[p][1] = round(hz[p][1] + kwh, 6)
            self.acc["pf_m"] = round(self.acc.get("pf_m", 0.0) - kwh, 4)  # steckt im WP-Zähler, aber nicht in U × I

    def heizstab_wert(self, p: str, i: int) -> float | None:
        """Heizstab im laufenden Zeitraum: i = 1 kWh, 2 min E1, 3 min E2, 4 Einschaltungen E1 beim Abtauen."""
        v = (self.acc.get("hz") or {}).get(p)
        if not v or v[0] != period_key(p, dt_util.now()):
            return 0.0 if v else None
        return round(v[i], 2)

    def abtau_kwh(self, p: str) -> float | None:
        """Wärmeentzug beim Abtauen im laufenden Zeitraum (day/week/month/year) in kWh."""
        v = (self.acc.get("abw") or {}).get(p)
        if not v or v[0] != period_key(p, dt_util.now()):
            return 0.0 if v else None
        return round(v[1], 2)

    def waerme_netto(self, brutto: float | None, p: str) -> float | None:
        """Wärme für COP/JAZ: mit Option abzüglich Wärmeentzug beim Abtauen, sonst unverändert."""
        if brutto is None or not self.abtau_abziehen:
            return brutto
        return round(max(brutto - (self.abtau_kwh(p) or 0.0), 0.0), 2)

    # ------------------------------------------------------------ Kältemittel-Füllmenge (Vermutung)
    def _t10(self, reg: int) -> float | None:
        v = self.s(reg)
        return None if v is None or v == -32768 else v / 10

    def ueberhitzung_soll(self) -> tuple[float | None, int | None]:
        """Eingestellte Soll-Überhitzung (Sauggas) der WP und welcher Parameter gerade gilt.

        Heizen nach Außentemperatur: P92 (≤ −5 °C), P93 (−5…5 °C), P94 (5…25 °C), P96 (≥ 25 °C); Kühlen: P95.
        Werkseitig je Modell verschieden (z. B. 9 kW 2–2,5 K, viele 3T-Modelle 0,5 K).
        """
        if self.u(REG_MODE) in (4, 5):
            p = 95
        else:
            t = self._t10(4360)
            if t is None:
                return None, None
            p = 92 if t <= -5 else 93 if t < 5 else 94 if t < 25 else 96
        v = self.s(addr(p))
        return (None if v is None else v / 10), p

    def _track_fuellung(self, ts: float, mono: float, running: bool | None) -> None:
        """Eine Probe je Minute aus stabilem Betrieb: Kompressor ≥ 15 min an, seit 10 min kein Abtauen, keine
        Ölrückführung, nicht Kühlen. Die letzten FUELL_N Proben (≈ 2 h Laufzeit) bleiben gespeichert."""
        self._kk_stabil = False
        abt = bool((self.u(_const.REG_STATUS) or 0) & (1 << 4))
        if abt and not self._kk_abt_alt:  # Abtau-Beginn: Ventil-Proben der 30 min davor zählen nicht (Verdampfer vereist)
            starts = [t for t in self.acc.get("kk_abtau_starts", []) if t >= ts - FUELL_MAX_ALTER]
            self.acc["kk_abtau_starts"] = starts + [round(ts)]
        self._kk_abt_alt = abt
        self._track_eev_pendel(ts, running and not abt and not ((self.u(_const.REG_OIL) or 0) & 1) and self.u(REG_MODE) not in (4, 5))
        if not running:
            self._kk_run = None
            self._kk_hz = []
            return
        if self._kk_run is None:
            self._kk_run = mono
        if ((self.u(_const.REG_STATUS) or 0) & (1 << 4)) or ((self.u(_const.REG_OIL) or 0) & 1) or self.u(REG_MODE) in (4, 5):
            self._kk_stoer = mono
        if mono - self._kk_run < 900 or (self._kk_stoer and mono - self._kk_stoer < 600):
            return
        self._kk_stabil = True
        hz = self.u(REG_FREQ)
        if hz is not None:
            self._kk_hz.append((mono, hz))
        self._kk_hz = [h for h in self._kk_hz if h[0] >= mono - HZ_RUHIG_S]
        if not self._kk_hz or max(h[1] for h in self._kk_hz) - min(h[1] for h in self._kk_hz) > HZ_RUHIG_SPANNE:
            return  # Frequenz ändert sich gerade: Drücke und Temperaturen laufen nach, keine Füllmengen-Probe
        buf = self.acc.setdefault("kk_buf", [])
        if buf and ts - buf[-1][0] < 60:
            return
        td, ts_, ty, tl, th = (self._t10(r) for r in (4359, 4361, 4364, 4385, 4386))
        vl, rl, eev = self._t10(4366), self._t10(4365), self.u(4376)
        soll = self.ueberhitzung_soll()[0]
        if None in (td, ts_, ty, tl, th, vl, rl, eev, soll):
            return
        buf.append([round(ts), round(th - ty, 1), round(ts_ - tl - soll, 1), round(td - th, 1), eev,
                    round(th - vl, 1), round(vl - rl, 1)])
        del buf[:-FUELL_N]
        snap = self.acc.setdefault("kk_snap", [])  # Momentaufnahmen für den Verlauf: alle 3 min, 24 h
        if not snap or ts - snap[-1][0] >= SNAP_S:
            snap.append(buf[-1] + [1 if self.eev_pendel() else 0])
            while snap and snap[0][0] < ts - 86400:
                snap.pop(0)
        while buf and buf[0][0] < ts - FUELL_MAX_ALTER:  # alte Proben (z. B. nach Tagen ohne Lauf) zählen nicht mehr
            buf.pop(0)

    def _track_eev_pendel(self, ts: float, ruhig: bool) -> None:
        """„Aufreißen“ des Ventils merken: innerhalb von 150 s um ≥ 30 Schritte auf (ohne Abtauen/Ölrückführung)."""
        if not ruhig:
            self._eev_q = []
            return
        ev = self.u(4376)
        if ev is None:
            return
        q = [p for p in getattr(self, "_eev_q", []) if p[0] >= ts - 150] + [(ts, ev)]
        self._eev_q = q
        lo = min(p[1] for p in q)
        auf = [e for e in self.acc.get("eev_auf", []) if e[0] >= ts - 2 * 3600]
        if ev - lo >= EEV_AUF_SCHRITTE and (not auf or ts - auf[-1][0] >= 300):
            auf.append([round(ts), lo, ev])
        self.acc["eev_auf"] = auf

    def eev_pendel(self) -> dict | None:
        """Pendelt das Ventil? ≥ 4× Aufreißen in 75 min, Abstand im Median 6–30 min, jeweils von (fast) der Mindestöffnung."""
        jetzt = time.time()
        auf = [e for e in self.acc.get("eev_auf", []) if e[0] >= jetzt - PENDEL_FENSTER_S]
        if len(auf) < PENDEL_MIN_N:
            return None
        iv = sorted((b[0] - a[0]) / 60 for a, b in zip(auf, auf[1:]))
        med = iv[len(iv) // 2]
        p64 = self.u(addr(64)) or 0
        unten = sorted(e[1] for e in auf)[len(auf) // 2]
        if not 6 <= med <= 30 or unten > p64 + 10:
            return None
        return {"aufreissen_75min": len(auf), "abstand_min": round(med, 1), "von_schritten": round(unten),
                "auf_schritte": round(sorted(e[2] for e in auf)[len(auf) // 2])}

    # ------------------------------------------------------------ Abtauung: Dauer merken, Zwangsabtauung
    def _track_abtauung(self, ts: float) -> None:
        """Beginn/Ende jeder Abtauung (Status-Bit 4): Dauern für den Fortschrittsbalken, Ende für die Sperre."""
        an = bool((self.u(_const.REG_STATUS) or 0) & (1 << 4))
        ab = self.acc.setdefault("abt", {"dauern": []})
        if an and not ab.get("an_seit"):
            ab["an_seit"] = round(ts)
        elif not an and ab.get("an_seit"):
            d = ts - ab.pop("an_seit")
            ab["ende"] = round(ts)
            if 60 <= d <= 30 * 60:
                ab["dauern"] = (ab["dauern"] + [round(d)])[-20:]
        z = self.acc.get("zwang") or {}
        lauf = z.get("lauf")
        if lauf:
            if lauf["phase"] == "wartet":
                if an:
                    lauf.update(phase="laeuft", abtau_start=round(ts))
                elif ts - lauf["start"] > ZWANG_WARTE_S:
                    lauf.update(phase="nicht_gestartet", ende=round(ts))
                    logbook.async_log_entry(self.hass, "Wärmepumpe", "Zwangsabtauung: Die WP hat nicht abgetaut", DOMAIN)
            elif lauf["phase"] == "laeuft" and not an:
                lauf.update(phase="fertig", ende=round(ts))
                logbook.async_log_entry(self.hass, "Wärmepumpe", f"Zwangsabtauung beendet nach {round((ts - lauf['abtau_start']) / 60, 1)} min".replace(".", ","), DOMAIN)
            elif lauf["phase"] in ("fertig", "nicht_gestartet") and ts - lauf.get("ende", ts) > 120:
                z.pop("lauf")  # Ergebnis 2 min zeigen, dann wieder bereit

    def zwang_status(self) -> dict:
        """Zustand für den Knopf „Zwangsabtauung“: bereit oder gesperrt (mit Grund), laufend (Phase, Fortschritt)."""
        jetzt = time.time()
        ab = self.acc.get("abt") or {}
        z = self.acc.get("zwang") or {}
        starts = [t for t in z.get("starts", []) if t >= jetzt - ZWANG_FENSTER_S]
        d = sorted(ab.get("dauern") or [300])
        typ = d[len(d) // 2]
        lauf = z.get("lauf")
        out = {"typische_dauer_s": typ, "zwang_in_3h": len(starts), "max_in_3h": ZWANG_MAX, "phase": "bereit", "grund": None, "frei_ab": None}
        if lauf:
            out.update(phase=lauf["phase"], start=lauf["start"], abtau_start=lauf.get("abtau_start"))
            return out
        hhmm = lambda t: dt_util.as_local(dt_util.utc_from_timestamp(t)).strftime("%H:%M")  # noqa: E731
        an = bool((self.u(_const.REG_STATUS) or 0) & (1 << 4))
        if self.u(REG_ON) != 1:
            out.update(phase="gesperrt", grund="Wärmepumpe ist aus")
        elif self.u(REG_MODE) in (4, 5):
            out.update(phase="gesperrt", grund="im Kühlbetrieb nicht möglich")
        elif an:
            out.update(phase="gesperrt", grund="Abtauung läuft gerade")
        elif ab.get("ende") and jetzt - ab["ende"] < ZWANG_ABSTAND_S:
            frei = ab["ende"] + ZWANG_ABSTAND_S
            out.update(phase="gesperrt", grund=f"letzte Abtauung erst um {hhmm(ab['ende'])} beendet", frei_ab=hhmm(frei))
        elif len(starts) >= ZWANG_MAX:
            frei = starts[0] + ZWANG_FENSTER_S
            out.update(phase="gesperrt", grund=f"schon {ZWANG_MAX}× in 3 Stunden – bleibt der Verdampfer vereist, liegt ein anderes Problem vor",
                       frei_ab=hhmm(frei))
        return out

    async def async_zwangsabtauung(self) -> None:
        st = self.zwang_status()
        if st["phase"] != "bereit":
            raise HomeAssistantError(f"Zwangsabtauung gesperrt: {st['grund']}" + (f" (wieder ab {st['frei_ab']})" if st.get("frei_ab") else ""))
        await self.async_write(_const.REG_FORCE_DEFROST, 1, wer="Hand")
        jetzt = round(time.time())
        z = self.acc.setdefault("zwang", {})
        z["starts"] = [t for t in z.get("starts", []) if t >= jetzt - ZWANG_FENSTER_S] + [jetzt]
        z["lauf"] = {"phase": "wartet", "start": jetzt}
        self._store.async_delay_save(lambda: self.acc, 5)
        logbook.async_log_entry(self.hass, "Wärmepumpe", "Zwangsabtauung gestartet (von Hand)", DOMAIN)
        self.async_update_listeners()

    def fuell_grenzen(self) -> dict[str, tuple[float, float]]:
        """Je Kennwert (Grenze „zu wenig“, Grenze „zu viel“) – dieselben wie in fuellung()."""
        p64 = self.u(addr(64))
        return {"sc": (2.0, 10.0), "dsh": (35.0, 6.0), "shd": (4.0, -1.5), "appr": (0.0, 6.0),
                "eev": (float(EEV_FAST_OFFEN), float((p64 if p64 is not None else 0) + 2))}

    def fuell_verlauf(self) -> dict:
        """Momentaufnahmen (ruhiger Betrieb, alle 3 min, 24 h) auf eine gemeinsame Skala gebracht: je Kennwert
        −1 = Grenze „zu wenig“, +1 = Grenze „zu viel“, 0 = Mitte. Dazu die Einordnung jedes Zeitpunkts mit
        derselben Regel wie die Karte (TH-Zeichen zusammen höchstens 2, „Verdacht“ nur mit unabhängigem Zeichen)."""
        g = self.fuell_grenzen()
        if "kk_snap" not in self.acc:  # erster Start: aus den vorhandenen Proben (je Minute) jede dritte übernehmen
            self.acc["kk_snap"] = [b for b in (self.acc.get("kk_buf") or [])[::3] if b[0] >= time.time() - 86400]

        ev_mitte = g["eev"][1] + EEV_MITTE_UEBER_P64

        def sk(v, k):
            lo, hi = g[k]
            if k == "eev":  # Ventil: Mitte = üblicher Arbeitsbereich knapp über P64, nicht die Mitte bis 420 Schritte
                return round((ev_mitte - v) / (ev_mitte - hi) if v <= ev_mitte else -(v - ev_mitte) / (lo - ev_mitte), 2)
            s = -1 + 2 * (v - lo) / (hi - lo)
            return round(max(s, 0.0) if k == "appr" else s, 2)  # TH − TOut zeigt nur Richtung „zu viel“
        punkte = []
        for p_ in self.acc.get("kk_snap") or []:
            t, sc, shd, dsh, eev, appr, spr = p_[:7]
            pendel = len(p_) > 7 and p_[7]
            ok = shd <= SH_OK_UEBER
            am = eev <= g["eev"][1]
            viel_th = (sc > 10 and ok) + (dsh < 6 and ok) + (appr > 6 and spr <= 7 and ok)
            viel_fr = (shd < -1.5) + (am and shd < 1)
            wen_th = (sc < 2) + (dsh > 35)
            wen_fr = (shd > 4 and not am) + (eev > EEV_FAST_OFFEN)
            pv, pw = min(viel_th, 2) + viel_fr, min(wen_th, 2) + wen_fr
            if pv >= 2 and not (sc > 10 and ok) and not pw:
                pv = 0  # ohne erhöhte Unterkühlung keine Überfüllung (siehe fuellung)
            st = ("drosselung" if sc > 10 and shd > DROSSEL_SH and am and not (pw >= 3 and wen_fr) else "widerspruechlich" if pv and pw else "verdacht_viel" if pv >= 3 and viel_fr else "verdacht_wenig" if pw >= 3 and wen_fr
                  else "tendenz_viel" if pv >= 2 else "tendenz_wenig" if pw >= 2 else "norm")
            if pendel and st != "norm":
                st = "pendel"
            punkte.append([t, sk(sc, "sc"), sk(dsh, "dsh"), sk(shd, "shd"), sk(appr, "appr"), sk(eev, "eev"), st,
                           sc, dsh, shd, appr, eev, spr])
        return {"grenzen": {k: list(v) for k, v in g.items()}, "eev_mitte": ev_mitte, "punkte": punkte}

    def fuellung(self) -> tuple[str, dict]:
        """Vermutung zur Kältemittel-Füllmenge aus den Medianen der letzten Proben (siehe _track_fuellung)."""
        buf = [b for b in self.acc.get("kk_buf") or [] if b[0] >= time.time() - FUELL_MAX_ALTER]
        n = len(buf)
        if n < FUELL_MIN:
            return "zu wenig Daten", {"proben": n, "proben_noetig": FUELL_MIN,
                                      "hinweis": "Bewertet wird erst nach etwa 30 Minuten stabilem Kompressorbetrieb."}

        def med(i):
            xs = sorted(b[i] for b in buf)
            return xs[n // 2] if n % 2 else round((xs[n // 2 - 1] + xs[n // 2]) / 2, 1)
        sc, shd, dsh, eev, appr, spr = (med(i) for i in range(1, 7))
        p64, p32 = self.u(addr(64)), self.u(addr(32))
        ab = self.acc.get("kk_abtau_starts", [])
        ev = [b[4] for b in buf if not any(s - VOR_ABTAU_S <= b[0] < s for s in ab)] or [b[4] for b in buf]
        n_ev = len(ev)
        anschlag = p64 if p64 is not None else 0  # P64 unbekannt: Kriterium „am Anschlag“ greift nicht
        am_min = round(100 * sum(1 for e in ev if e <= anschlag + 2) / n_ev) if p64 is not None else 0
        offen = round(100 * sum(1 for e in ev if e > EEV_FAST_OFFEN) / n_ev)
        # Diagnose-Matrix der Kältetechnik: Überfüllung = Unterkühlung hoch UND Überhitzung niedrig/normal. Ist die
        # Überhitzung dabei hoch, staut sich das Kältemittel nicht wegen der Menge, sondern weil zu wenig durchs Ventil
        # kommt (Ventil drosselt, Engstelle) – dann zählen die „zu viel“-Zeichen nicht.
        sh_ok = shd <= SH_OK_UEBER
        k = [  # (Richtung, Kennwert, Wert, Einheit, Bedingung, erfüllt)
            ("zu viel", "Unterkühlung (TH − Ty)", sc, "K", "> 10 K, zählt nur bei Überhitzung ≤ Soll + 1 K", sc > 10 and sh_ok),
            ("zu viel", "Heißgas-Überhitzung (Td − TH)", dsh, "K", "< 6 K, zählt nur bei Überhitzung ≤ Soll + 1 K", dsh < 6 and sh_ok),
            ("zu viel", "Überhitzung unter Soll", shd, "K", "< −1,5 K", shd < -1.5),
            ("zu viel", "Kondensation über Vorlauf (TH − TOut), Spreizung ≤ 7 K", appr, "K", "> 6 K, zählt nur bei Überhitzung ≤ Soll + 1 K",
             appr > 6 and spr <= 7 and sh_ok),
            ("zu viel", f"EEV am Anschlag zu (Mindestöffnung P64 = {anschlag}), Überhitzung nicht über Soll", am_min, "% der Zeit",
             "> 50 %", am_min > 50 and shd < 1),
            ("zu wenig", "Unterkühlung (TH − Ty)", sc, "K", "< 2 K", sc < 2),
            ("zu wenig", "Heißgas-Überhitzung (Td − TH)", dsh, "K", "> 35 K", dsh > 35),
            ("zu wenig", "Überhitzung über Soll, Ventil nicht am Anschlag", shd, "K", "> 4 K", shd > 4 and am_min <= 50),
            ("zu wenig", f"EEV fast ganz offen (> {EEV_FAST_OFFEN} von 480 Schritten)", offen, "% der Zeit", "> 50 %", offen > 50),
        ]
        drossel = sc > 10 and shd > DROSSEL_SH and am_min > 50
        # Unterkühlung, Heißgas-Überhitzung und TH − TOut hängen alle an TH (aus dem Hochdruck Pd gerechnet) – sie sind
        # nicht unabhängig. Zusammen zählen sie höchstens 2 Punkte; „Verdacht“ braucht zusätzlich ein Zeichen, das
        # nicht an TH hängt (Überhitzung, Ventil).
        th_k = {"Unterkühlung (TH − Ty)", "Heißgas-Überhitzung (Td − TH)", "Kondensation über Vorlauf (TH − TOut), Spreizung ≤ 7 K"}

        def punkte(richtung):
            th = sum(1 for r, name, *_, ok in k if ok and r == richtung and name in th_k)
            frei = sum(1 for r, name, *_, ok in k if ok and r == richtung and name not in th_k)
            return min(th, 2) + frei, th, frei
        viel, viel_th, viel_frei = punkte("zu viel")
        wenig, wenig_th, wenig_frei = punkte("zu wenig")
        zust = []  # weitere Auffälligkeiten des Ventils, die nicht direkt auf die Füllmenge zeigen
        if p32 is not None and p32 != 3:
            zust.append(f"EEV-Regelart P32 = {p32} (nicht 3 = Sauggas-Überhitzung) – die Überhitzungs-Kriterien sagen dann wenig.")
        spanne = max(ev) - min(ev)
        if n >= 60 and spanne <= 3:
            wo = ("auf der Mindestöffnung P64" if p64 is not None and min(ev) <= anschlag + 2 else "ganz offen" if min(ev) > EEV_FAST_OFFEN
                  else f"bei {min(ev)} Schritten")
            zust.append(f"Das Ventil bewegt sich nicht: {n} min lang {wo} (Spanne {spanne} Schritte)"
                        + (f", obwohl die Überhitzung {shd:+.1f} K vom Soll abweicht – regelt die EEV noch?".replace(".", ",", 1) if abs(shd) > 2 else "."))
        elif am_min > 50 and not (am_min > 50 and shd < 1):
            zust.append(f"Das Ventil steht {am_min} % der Zeit auf der Mindestöffnung P64 ({anschlag}), die Überhitzung liegt aber über Soll.")
        pendel = self.eev_pendel()
        if drossel and not (wenig >= 3 and wenig_frei):
            st = "Hinweis: Ventil drosselt"
            de = lambda v: f"{v:+.1f}".replace(".", ",")  # noqa: E731
            zust.insert(0, f"Unterkühlung hoch ({de(sc)} K) und Überhitzung über Soll ({de(shd)} K), das Ventil steht {am_min} % der "
                           "Zeit auf der Mindestöffnung: Das Kältemittel staut sich, weil zu wenig durchs Ventil kommt – das spricht "
                           "für Drosselung (Ventil, Filter, Engstelle), nicht für zu viel Kältemittel.")
        elif viel and wenig:
            st = "widersprüchlich"
        elif viel >= 2 and not k[0][5] and not wenig:
            # ohne erhöhte Unterkühlung keine Überfüllung: Heißgas niedrig + Ventil am Anschlag heißt dann eher, dass das
            # Ventil bei kleiner Leistung nicht weiter drosseln kann (Mindestöffnung P64)
            st = "unauffällig"
            zust.insert(0, "Heißgas-Überhitzung niedrig und/oder Ventil auf der Mindestöffnung, die Unterkühlung ist aber normal – "
                           "ohne erhöhte Unterkühlung ist das keine Überfüllung, eher die Grenze des Ventils bei kleiner Leistung.")
        elif (viel >= 3 and viel_frei) or (wenig >= 3 and wenig_frei):
            st = "Verdacht: " + ("zu viel" if viel else "zu wenig") + " Kältemittel"
        elif viel >= 2 or wenig >= 2:
            st = "Tendenz: eher " + ("zu viel" if viel else "zu wenig")
        else:
            st = "unauffällig"
        if pendel and st != "unauffällig":
            ohne = st
            st = "Hinweis: Ventil pendelt"
            zust.insert(0, f"Das Ventil pendelt: In den letzten 75 min ist es {pendel['aufreissen_75min']}× von etwa {pendel['von_schritten']} auf "
                           f"{pendel['auf_schritte']} Schritte aufgerissen, im Mittel alle {str(pendel['abstand_min']).replace('.', ',')} min. Dazwischen steht es "
                           "auf der Mindestöffnung – Unterkühlung und Überhitzung schwanken dadurch stark, die Werte sagen dann nichts "
                           "über die Füllmenge. Ursache ist die Regelung des Ventils "
                           "(P89/P90) oder ein träger Sauggas-Fühler, nicht die Kältemittelmenge.")
        elif pendel:
            zust.insert(0, f"Das Ventil pendelt (in 75 min {pendel['aufreissen_75min']}× aufgerissen, im Mittel alle "
                           f"{str(pendel['abstand_min']).replace('.', ',')} min) – die Bewertung ist trotzdem unauffällig.")
        # Einschätzung wie in der Grafik: Unterkühlung und Überhitzung ZUSAMMEN (Median), die Zeichen oben bleiben zum Nachvollziehen.
        # Ventil-Hinweise (drosselt, pendelt) stehen in den Zuständen, sind aber kein Urteil über die Füllmenge.
        zeichen = st
        a_ = (sc - 6) / 4
        viel_i = min(a_, 3 if shd <= 1 else 3 - (shd - 1) * 1.5)
        wenig_i = min(-a_, (shd - 1) / 3)
        f_ = viel_i if viel_i > 0 else -wenig_i if wenig_i > 0 else 0.0
        st = ("Verdacht: zu viel Kältemittel" if f_ >= 2 else "Tendenz: eher zu viel" if f_ >= 1 else
              "Verdacht: zu wenig Kältemittel" if f_ <= -2 else "Tendenz: eher zu wenig" if f_ <= -1 else "unauffällig")
        return st, {
            "einschaetzung_wert": round(f_, 2), "bewertung_nach_zeichen": zeichen,
            "proben": n, "seit": dt_util.as_local(dt_util.utc_from_timestamp(buf[0][0])).strftime("%d.%m. %H:%M"),
            "letzte_probe": dt_util.as_local(dt_util.utc_from_timestamp(buf[-1][0])).strftime("%d.%m. %H:%M"),
            "unterkuehlung_k": sc, "ueberhitzung_abweichung_k": shd, "heissgas_ueberhitzung_k": dsh, "eev_schritte": eev,
            "kondensation_ueber_vorlauf_k": appr, "spreizung_k": spr,
            "eev_am_minimum_prozent": am_min, "eev_ganz_offen_prozent": offen, "eev_spanne": spanne, "p64_mindestoeffnung": p64,
            "p32_regelart": p32, "anzeichen_zu_viel": viel, "anzeichen_zu_wenig": wenig,
            "zeichen_an_th": {"zu viel": viel_th, "zu wenig": wenig_th}, "eev_proben_ohne_vor_abtau": n_ev, "eev_pendel": pendel,
            "kriterien_je_richtung": sum(1 for x in k if x[0] == "zu viel"), "zustaende": zust,
            "kriterien": [{"richtung": r, "kennwert": name, "wert": v, "einheit": e, "grenze": g, "erfuellt": ok, "an_th": name in th_k}
                          for r, name, v, e, g, ok in k],
        }

    def _track_spannung(self, now: datetime) -> None:
        acc, day = self.acc, period_key("day", now)
        if self.spannung_quelle == _const.SPANNUNG_WP:
            acc.pop("uk_tag", None)
            acc.pop("uk_sum", None)
            return
        s = acc.setdefault("uk_sum", [0.0, 0])
        if self.compressor_running and self.spannung_quelle != _const.SPANNUNG_WP and self.u(4381):
            s[0], s[1] = s[0] + self.spannung_faktor, s[1] + 1
        tag = acc.get("uk_tag")
        if tag is None:
            acc["uk_tag"] = [day, 1.0]  # erster Tag: noch keine Korrektur (sonst Sprung in „heute“)
        elif self._neuer_wp_tag(now, tag[0]):  # nach dem Tagesreset der WP-Zähler (≈ 00:15)
            f = round(s[0] / s[1], 3) if s[1] >= 60 else tag[1]
            acc["uk_tag"], acc["uk_sum"] = [day, min(max(f, 0.8), 1.25)], [0.0, 0]

    # ------------------------------------------------------------ 3-phasige Modelle („-3T“)
    @property
    def phasen(self) -> int:
        return 3 if self.modell.endswith("-3T") else 1

    @property
    def phasen_faktor(self) -> float:
        """Die WP meldet Spannung und Strom nur einer Phase: × 3 bei Phasenspannung (≈ 230 V), × √3 bei Leiterspannung (≈ 400 V)."""
        if self.phasen == 1:
            return 1
        u = self.spannung
        return 3 ** 0.5 if u is not None and u > 300 else 3

    @property
    def zaehler_verhaeltnis(self) -> float | None:
        """Stromzähler der WP ÷ (U × I einer Phase) über die Zeit; None, solange unter 2 kWh gezählt sind."""
        m, ui = self.acc.get("pf_m", 0.0), self.acc.get("pf_ui", 0.0)
        return None if m < 2 or ui <= 0 else m / ui

    @property
    def strom_faktor(self) -> float:
        """Faktor für den Stromzähler der WP (kWh).

        1-phasig: 1. 3-phasig: Zählt die WP alle Phasen, liegt das Verhältnis Zähler ÷ (U × I) deutlich über 1
        (≈ 3 × Leistungsfaktor) – dann bleibt der Zähler, wie er ist. Liegt es bei ≈ 1, zählt sie nur eine Phase –
        dann × Phasenfaktor. Solange noch zu wenig gezählt ist: × Phasenfaktor (Annahme).
        """
        if self.phasen == 1:
            return 1
        r = self.zaehler_verhaeltnis
        return 1 if r is not None and r > 1.2 else self.phasen_faktor

    def _track_power_factor(self, ts: float) -> None:
        """Faktor Wirk-/Scheinleistung laufend am Stromzähler der WP abgleichen.

        U × I überschätzt den Verbrauch (Leistungsfaktor < 1). Verglichen wird die über die Zeit
        summierte Scheinleistung mit dem, was der WP-Zähler im selben Zeitraum gezählt hat. Ab 20 kWh
        werden beide Summen halbiert, ältere Tage verlieren so langsam an Gewicht.
        """
        dt = 0.0 if self._ui_ts is None else min(ts - self._ui_ts, 120)
        self._ui_ts = ts
        va = self.apparent_power()
        if va is None or dt <= 0:
            return
        acc = self.acc
        cfg = self.ext_cfg("strom")
        if cfg and not cfg["p"]:  # eigener Stromzähler ohne eigene Leistung: U × I an diesem abgleichen
            acc["pfx_ui"] = round(acc.get("pfx_ui", 0.0) + va * dt / 3_600_000, 4)
            if acc.get("pfx_m", 0.0) >= 20:
                acc["pfx_m"], acc["pfx_ui"] = acc["pfx_m"] / 2, acc["pfx_ui"] / 2
        va /= self.phasen_faktor * self.spannung_faktor  # roh: U × I einer Phase mit der Spannung der WP
        acc["pf_ui"] = round(acc.get("pf_ui", 0.0) + va * dt / 3_600_000, 4)
        acc.setdefault("pf_m", 0.0)
        if acc["pf_m"] >= 20:
            acc["pf_m"], acc["pf_ui"] = acc["pf_m"] / 2, acc["pf_ui"] / 2

    @property
    def power_factor(self) -> float | None:
        """Wirk-/Scheinleistung (0,5…1); None, solange zu wenig gezählt wurde (unter 2 kWh).

        Gezählt wird ungefaktort (U × I einer Phase gegen den Rohwert des WP-Zählers). Zählt die WP bei einem
        3-phasigen Modell alle Phasen, steckt der Phasenfaktor im Verhältnis und wird herausgerechnet.
        """
        r = self.zaehler_verhaeltnis
        if r is None:
            return None
        k = self.phasen_faktor / self.strom_faktor
        return min(max(r / k, 0.5), 1.0)

    def electric_power(self, wp: bool = False) -> float | None:
        """Elektrische Leistung der WP in W: eigener Leistungssensor (Optionen), sonst Scheinleistung × Abgleichfaktor."""
        cfg = None if wp else self.ext_cfg("strom")
        if cfg and cfg["p"]:
            w = self._power_w(cfg["p"])
            return None if w is None else round(max(w, 0.0))
        va = self.apparent_power()
        if va is None:
            return None
        return round(va * (self.leistung_abgleich()[0] or 1.0))

    def leistung_abgleich(self) -> tuple[float | None, str | None]:
        """Faktor für U × I und womit abgeglichen wird.

        Eigener Stromzähler ohne eigene Leistung: am eigenen Zähler (ab 2 kWh, bis dahin am WP-Zähler).
        Eigene Leistung gewählt: kein Abgleich (None, None).
        """
        cfg = self.ext_cfg("strom")
        if cfg and cfg["p"]:
            return None, None
        if cfg:
            m, ui = self.acc.get("pfx_m", 0.0), self.acc.get("pfx_ui", 0.0)
            if m >= 2 and ui > 0:
                return min(max(m / ui, 0.5), 1.0), "eigener Zähler"
        return self.power_factor, "WP-Zähler"

    def thermal_kw(self, wp: bool = False) -> float | None:
        """Wärmeleistung in kW: Leistung des eigenen Wärmemengenzählers, sonst Durchfluss × Spreizung der WP
        (mit Wärmemengenzähler ohne Leistung: am Zähler abgeglichen)."""
        cfg = None if wp else self.ext_cfg("waerme")
        if cfg and cfg["p"]:
            w = self._power_w(cfg["p"])
            return None if w is None else round(max(w, 0.0) / 1000, 2)
        kw = self._thermal_raw()
        if kw is None:
            return None
        f = self.waerme_abgleich if cfg else None
        return round(kw * (f or 1.0), 2)

    def _thermal_raw(self) -> float | None:
        """Durchfluss × Spreizung der WP in kW."""
        q, vl, rl = self.u(4368), self.s(4366), self.s(4365)
        if q is None or vl is None or rl is None or -32768 in (vl, rl):
            return None
        return max(round((q / 10) * ((vl - rl) / 10) * 0.0698, 2), 0)

    @property
    def waerme_abgleich(self) -> float | None:
        """Wärmemengenzähler ÷ (Durchfluss × Spreizung) über die Zeit (0,5…1,5); None unter 2 kWh oder ohne Zähler."""
        cfg = self.ext_cfg("waerme")
        m, ui = self.acc.get("pwx_m", 0.0), self.acc.get("pwx_ui", 0.0)
        if not cfg or cfg["p"] or m < 2 or ui <= 0:
            return None
        return min(max(m / ui, 0.5), 1.5)

    def _track_waerme_abgleich(self, ts: float) -> None:
        """Wärmemengenzähler ohne eigene Leistung: Durchfluss × Spreizung über die Zeit aufsummieren (Gegenstück zu pwx_m)."""
        last, self._th_ts = getattr(self, "_th_ts", None), ts
        cfg = self.ext_cfg("waerme")
        kw = self._thermal_raw()
        if not cfg or cfg["p"] or kw is None or last is None:
            return
        dt = min(ts - last, 120)
        if dt <= 0:
            return
        acc = self.acc
        acc["pwx_ui"] = round(acc.get("pwx_ui", 0.0) + kw * dt / 3600, 4)
        if acc.get("pwx_m", 0.0) >= 50:
            acc["pwx_m"], acc["pwx_ui"] = acc["pwx_m"] / 2, acc["pwx_ui"] / 2

    def power_sources(self) -> dict[str, float] | None:
        """Aktuelle Leistung nach Herkunft (W), gleiche Reihenfolge wie beim Zählen: Netz, Akku, PV."""
        p = self.electric_power()
        if p is None or not self.grid_sensor:
            return None
        g, b = quellen_teilen(p, 3_600_000, self._grid_signed(), self._batt_signed(), self._pv_w())  # W statt kWh
        return {"netz": round(g), "akku": round(b), "pv": round(max(p - g - b, 0))}

    # ------------------------------------------------------------ Einsparungen
    def _track_ledger(self, now: datetime) -> None:
        """Wärme und Strom je Monat aus den Monatszählern der WP (laufendes Jahr) festhalten.

        Die WP kennt nur die Monate des laufenden Jahres; was hier gespeichert ist, bleibt auch
        nach dem Jahreswechsel erhalten und ergibt so die Vorjahre.
        """
        led = self.acc.setdefault("ledger", {})
        for kind, m0 in (("w", 5175), ("s", 5309)):
            name = "waerme" if kind == "w" else "strom"
            xm = (((self.acc.get("x") or {}).get(name) or {}).get("monate") or {}) if self.ext(name) else {}
            for i in range(now.month):
                if i == now.month - 1:
                    v = self.energy_month_display(name)
                elif f"{now.year}-{i + 1:02d}" in xm:
                    v = xm[f"{now.year}-{i + 1:02d}"]  # Monat mit eigenem Zähler gezählt
                else:
                    raw = self.regs.get(m0 + i)
                    v = None if raw is None else s16(raw) / 10 * self._ef(name)
                if v is not None:
                    led.setdefault(f"{now.year}-{i + 1:02d}", {})[kind] = round(v, 1)

    # ------------------------------------------------------------ Eigene Regelung (P09 sanft verschieben)
    def _temp(self, entity_id: str | None) -> float | None:
        st = self.hass.states.get(entity_id) if entity_id else None
        try:
            return float(st.state)
        except (AttributeError, TypeError, ValueError):
            return None

    @property
    def outdoor_ext(self) -> float | None:
        return self._temp(self.entry.options.get(CONF_OUTDOOR_SENSOR))

    def raumfuehler(self) -> dict[str, list]:
        """Raumfühler aufteilen in ok und ausgefallen: „nicht verfügbar“/kein Zahlenwert oder seit RAUM_STILL_S keine
        Meldung mehr (HA merkt sich mit last_reported auch Meldungen mit gleichem Wert – ein hängender Fühler fällt so auf)."""
        ok, aus = [], []
        jetzt = dt_util.utcnow()
        for e in self.entry.options.get(CONF_ROOM_SENSORS) or []:
            st = self.hass.states.get(e)
            name = (st.attributes.get("friendly_name") if st else None) or e
            try:
                v = float(st.state)
            except (AttributeError, TypeError, ValueError):
                v = None
            if v is None:
                aus.append({"entity": e, "name": name, "grund": "liefert keinen Wert" + (f" ({st.state})" if st else " (nicht gefunden)"),
                            "seit": dt_util.as_local(st.last_changed).strftime("%d.%m. %H:%M") if st else None})
                continue
            zuletzt = getattr(st, "last_reported", None) or st.last_updated
            if (jetzt - zuletzt).total_seconds() > RAUM_STILL_S:
                aus.append({"entity": e, "name": name, "grund": f"meldet seit über {RAUM_STILL_S // 3600} h nichts mehr (letzter Wert {v:.1f} °C)".replace(".", ",", 1),
                            "seit": dt_util.as_local(zuletzt).strftime("%d.%m. %H:%M")})
                continue
            ok.append((e, v))
        return {"ok": ok, "aus": aus}

    @property
    def room_now(self) -> float | None:
        """Mittel der Raumfühler, die gerade liefern (ausgefallene zählen nicht)."""
        from .regelung import mean

        return mean([v for _, v in self.raumfuehler()["ok"]])

    def _raumfuehler_melden(self, now_ts: float) -> None:
        """Ausfall eines Raumfühlers ab RAUM_MELDEN_S melden (HA-Glocke, optional Benachrichtigungsdienst), Rückkehr auch."""
        rf = self.raumfuehler()
        aus = {a["entity"]: a for a in rf["aus"]}
        seit = self.__dict__.setdefault("_rf_seit", {})
        for e in list(seit):
            if e not in aus:
                seit.pop(e)
        for e in aus:
            seit.setdefault(e, now_ts)
        gemeldet = set(self.rg.get("rf_gemeldet", []))
        faellig = {e for e, t in seit.items() if now_ts - t >= RAUM_MELDEN_S}
        if faellig - gemeldet:
            alle = not rf["ok"]
            text = "\n".join(f"- **{aus[e]['name']}** {aus[e]['grund']}, seit {aus[e]['seit']}" for e in sorted(faellig))
            text += ("\n\nKein Raumfühler liefert mehr: Die Raum-Nachführung der Regelung ist eingefroren, P09 bleibt beim Gelernten. "
                     "Sonne, Prognose und Vorladen arbeiten weiter." if alle else
                     "\n\nGerechnet wird mit den übrigen Raumfühlern.")
            persistent_notification.async_create(self.hass, text, "Wärmepumpe: Raumfühler ausgefallen", "avarma_raumfuehler")
            self._notify("⚠️ Wärmepumpe: Raumfühler ausgefallen", ", ".join(aus[e]["name"] for e in sorted(faellig)))
            logbook.async_log_entry(self.hass, "Wärmepumpe", "Raumfühler ausgefallen: " + ", ".join(aus[e]["name"] for e in sorted(faellig)), DOMAIN)
        if gemeldet and not faellig:
            persistent_notification.async_dismiss(self.hass, "avarma_raumfuehler")
            self._notify("Wärmepumpe: Raumfühler wieder da", "Alle Raumfühler liefern wieder Werte.")
            logbook.async_log_entry(self.hass, "Wärmepumpe", "Raumfühler liefern wieder Werte", DOMAIN)
        self.rg["rf_gemeldet"] = sorted(faellig)

    @property
    def nacht(self) -> bool | None:
        """Nachtmodus der WP gerade wirksam: P17 = 1 und die WP-Uhr steht im Fenster P15 (Start) bis P16 (Ende).

        Ende gilt ausschließlich (P16 = 6 → bis 05:59). Ohne WP-Uhr zählt die HA-Zeit. None = unbekannt.
        """
        an, start, ende = self.s(addr(17)), self.s(addr(15)), self.s(addr(16))
        if an is None:
            return None
        if an != 1 or start is None or ende is None or start == ende:
            return False
        t = self.u(_const.REG_CLOCK_TIME)
        h = t // 256 if t is not None and 0 <= t // 256 <= 23 else dt_util.now().hour
        return start <= h < ende if start < ende else (h >= start or h < ende)

    @property
    def nacht_dauerhaft(self) -> bool:
        """Nachtmodus rund um die Uhr: P17 = 1 und Start = Ende (P15 = P16). Die WP fährt dann ganztags leiser
        (von Nutzern beobachtet). Für die Regelung ist das der Normalzustand – sie lernt dabei wie tagsüber;
        nur ein zeitlich begrenztes Nachtfenster (`nacht`) pausiert das Lernen."""
        an, start, ende = self.s(addr(17)), self.s(addr(15)), self.s(addr(16))
        return an == 1 and start is not None and start == ende

    # ------------------------------------------------------------ Zeitprogramm (Schaltuhr)
    @property
    def zp(self) -> dict[str, Any]:
        return self.acc.setdefault("zp", {"aktiv": False, "eintraege": [], "log": []})

    def _zp_log(self, text: str, ok: bool = True) -> None:
        log = self.zp.setdefault("log", [])
        log.append({"zeit": dt_util.now().strftime("%d.%m. %H:%M"), "text": text, "ok": ok})
        del log[:-20]

    async def async_zp_setzen(self, aktiv: bool | None = None, eintraege: list | None = None) -> None:
        """Zeitprogramm speichern (Einträge und/oder Hauptschalter). Beim Einschalten wird der aktuell fällige Stand
        nachgeholt, damit die WP gleich so läuft, wie es der Plan für jetzt vorsieht."""
        from . import zeitprogramm as Z

        zp = self.zp
        if eintraege is not None:
            try:
                zp["eintraege"] = Z.pruefen(eintraege)
            except (ValueError, TypeError) as err:
                raise HomeAssistantError(f"Zeitprogramm nicht gespeichert: {err}") from err
        war = zp.get("aktiv", False)
        if aktiv is not None:
            zp["aktiv"] = bool(aktiv)
        zp["bis"] = time.time()
        if aktiv is not None and aktiv != war:
            self._zp_log("Zeitprogramm " + ("eingeschaltet" if aktiv else "ausgeschaltet"))
            logbook.async_log_entry(self.hass, "Wärmepumpe", "Zeitprogramm " + ("eingeschaltet" if aktiv else "ausgeschaltet"), DOMAIN)
        if zp["aktiv"] and (aktiv and not war or eintraege is not None):
            await self.async_zp_nachholen("Plan für jetzt")
        self._store.async_delay_save(lambda: self.acc, 5)
        self.async_update_listeners()

    async def async_zp_nachholen(self, grund: str) -> None:
        """Je Register den zuletzt fälligen Schaltbefehl anwenden (beim Einschalten, nach Neustart)."""
        from . import zeitprogramm as Z

        if not self.zp.get("aktiv"):
            return
        for _reg, (t, e) in Z.letzter_stand(self.zp.get("eintraege", []), dt_util.now()).items():
            await self._zp_ausfuehren(e, f"{grund} ({Z.TAGE[t.weekday()]} {t.strftime('%H:%M')})")

    async def async_zp_minute(self, now: datetime) -> None:
        """Jede Minute: fällige Schaltzeiten seit dem letzten Durchlauf ausführen (verpasst wird nichts, auch wenn ein
        Durchlauf etwas später kommt)."""
        from . import zeitprogramm as Z

        zp = self.zp
        jetzt = time.time()
        bis = zp.get("bis") or jetzt
        zp["bis"] = jetzt
        if zp.get("aktiv") and self.seite_aus("zeitprogramm"):  # wie bei der Regelung: abgewählt = schaltet nicht
            zp["aktiv"] = False
            zp.pop("warte", None)
            self._zp_log("Zeitprogramm ausgeschaltet (Seite in den Optionen abgewählt)")
            logbook.async_log_entry(self.hass, "Wärmepumpe", "Zeitprogramm ausgeschaltet (Seite „Zeitprogramm“ in den Optionen abgewählt)", DOMAIN)
            self._store.async_delay_save(lambda: self.acc, 5)
            self.async_update_listeners()
            return
        if not zp.get("aktiv") or jetzt - bis > 3600:  # nach langer Pause nicht alles nachspielen (das macht das Nachholen)
            zp.pop("warte", None) if not zp.get("aktiv") else None
            return
        w = zp.get("warte")
        if w:
            e = next((x for x in zp.get("eintraege", []) if x["id"] == w["id"]), None)
            zp.pop("warte")
            if e:
                await self._zp_ausfuehren(e, w["grund"], aufschub_seit=w["seit"])
        von = dt_util.as_local(dt_util.utc_from_timestamp(bis))
        for t, e in Z.faellig(zp.get("eintraege", []), von, dt_util.as_local(dt_util.utc_from_timestamp(jetzt))):
            await self._zp_ausfuehren(e, f"Schaltzeit {t.strftime('%H:%M')}")

    def zp_blockiert(self) -> str | None:
        """Läuft gerade eine Warmwasser-Ladung oder Legionellenschaltung? (dann nicht auf „ohne Warmwasser“ schalten)"""
        if (self.u(_const.REG_STATUS) or 0) & (1 << 8):
            return "Legionellenschaltung läuft"
        if self.u(4612) == 1 and self.compressor_running:
            return "Warmwasser wird gerade geladen"
        return None

    async def _zp_ausfuehren(self, e: dict, grund: str, aufschub_seit: float | None = None) -> None:
        from . import zeitprogramm as Z

        reg, wert, name = Z.AKTIONEN[e["aktion"]]
        w = self.zp.get("warte")
        if w and w["id"] != e["id"]:
            alt = next((x for x in self.zp.get("eintraege", []) if x["id"] == w["id"]), None)
            if alt is None or Z.AKTIONEN[alt["aktion"]][0] == reg:  # neuere Schaltung für dasselbe ersetzt die aufgeschobene
                self.zp.pop("warte", None)
        if e["aktion"] == "aus":  # Frostschutz der WP im Aus-Zustand nicht dokumentiert → bei Frost nicht ausschalten
            t4 = self.s(4360)
            if t4 is not None and t4 / 10 < Z.FROST_GRENZE:
                self._zp_log(f"{grund}: {name} – nicht ausgeführt, außen {t4 / 10:.1f} °C (Frost)".replace(".", ","), ok=False)
                return
        if e["aktion"] in Z.OHNE_WW and self.u(addr(63)) == 1 and self.u(reg) != wert:
            blk = self.zp_blockiert()
            jetzt = time.time()
            if blk and (aufschub_seit is None or jetzt - aufschub_seit < Z.AUFSCHUB_S):
                if aufschub_seit is None:
                    self._zp_log(f"{grund}: {name} – aufgeschoben, {blk}")
                self.zp["warte"] = {"id": e["id"], "grund": grund, "seit": aufschub_seit or jetzt, "warum": blk}
                return
            if blk:
                grund += f" (nach {round(Z.AUFSCHUB_S / 60)} min Aufschub trotz: {blk})"
        ist = self.u(reg)
        if ist is None:
            self._zp_log(f"{grund}: {name} – keine Verbindung zur WP", ok=False)
            return
        if ist == wert:
            self._zp_log(f"{grund}: {name} (war schon so)")
            return
        try:
            await self.async_write(reg, wert, wer="Zeitprogramm")
        except HomeAssistantError as err:
            self._zp_log(f"{grund}: {name} – fehlgeschlagen ({err})", ok=False)
            return
        if self.u(reg) != wert:  # async_write liest nach – die WP kann einen Wert ablehnen (z. B. Warmwasser ohne Speicher)
            warum = (" – Warmwasser ist an dieser WP aus (P63 = 0)" if e["aktion"] in ("heizen_ww", "ww", "kuehlen_ww")
                     and self.u(addr(63)) == 0 else "")
            self._zp_log(f"{grund}: {name} – von der WP nicht übernommen{warum}", ok=False)
            logbook.async_log_entry(self.hass, "Wärmepumpe", f"Zeitprogramm: {name} von der WP nicht übernommen{warum}", DOMAIN)
            return
        self._zp_log(f"{grund}: {name}")
        logbook.async_log_entry(self.hass, "Wärmepumpe", f"Zeitprogramm: {name} ({grund})", DOMAIN)
        self._store.async_delay_save(lambda: self.acc, 5)

    def zp_info(self) -> dict[str, Any]:
        from . import zeitprogramm as Z

        zp = self.zp
        ein = zp.get("eintraege", [])
        n = Z.naechste(ein, dt_util.now()) if zp.get("aktiv") else None
        heute = dt_util.now().date()
        def wann(t):
            d = (t.date() - heute).days
            return ("heute" if d == 0 else "morgen" if d == 1 else Z.TAGE[t.weekday()]) + " " + t.strftime("%H:%M")
        p = lambda n, f=1: None if self.s(addr(n)) is None else round(self.s(addr(n)) * f, 1)  # noqa: E731
        ww_ok = None if self.u(addr(63)) is None else self.u(addr(63)) == 1
        lg = {"modus": p(14), "intervall_tage": p(10), "startstunde": p(11), "dauer_min": p(12), "temperatur": p(13, 0.1)}
        warn = []
        if ww_ok and lg["modus"] is not None and lg["modus"] != 2 and lg["startstunde"] is not None and zp.get("aktiv"):
            tage = Z.legionellen_konflikt(ein, int(lg["startstunde"]))
            if tage:
                warn.append(f"Die Legionellenschaltung startet um {int(lg['startstunde']):02d}:00 – laut Zeitprogramm ist dann "
                            f"{'täglich' if len(tage) == 7 else 'am ' + ', '.join(Z.TAGE[d] for d in tage)} kein Warmwasser erlaubt. "
                            "Bitte ein Warmwasser-Fenster um diese Uhrzeit legen oder P11 verschieben.")
        w = zp.get("warte")
        return {"aktiv": bool(zp.get("aktiv")), "eintraege": [dict(e, text=Z.text(e)) for e in ein],
                "ww": {"moeglich": ww_ok, "soll": p(4), "hysterese": p(7, 0.1), "legionellen": lg},
                "warnungen": warn, "wartet": (f"{w['warum']} – Schaltung wird nachgeholt, sobald sie fertig ist (höchstens 60 min)" if w else None),
                "frost": None if self.s(4360) is None else self.s(4360) / 10 < Z.FROST_GRENZE,
                "naechste": f"{wann(n[0])} → {Z.AKTIONEN[n[1]['aktion']][2]}" if n else None,
                "naechste_ts": n[0].timestamp() if n else None, "log": list(reversed(zp.get("log", [])[-10:])),
                "aktionen": {k: v[2] for k, v in Z.AKTIONEN.items()}, "betriebsart": _const.MODES.get(self.u(REG_MODE)),
                "ein": self.u(REG_ON) == 1 if self.u(REG_ON) is not None else None,
                "warmwasser_moeglich": None if self.u(addr(63)) is None else self.u(addr(63)) == 1}

    @property
    def rg(self) -> dict[str, Any]:
        return self.acc.setdefault("rg", {"on": False, "soll": 22.0, "max": 5.0, "lern": 0.0, "lern_ts": 0.0, "write_ts": 0.0})

    def p09(self) -> float | None:
        v = self.s(addr(9))
        return None if v is None else v / 10

    @property
    def rg_fein(self) -> dict[str, float]:
        """Feineinstellung der Raum-Nachführung (Profil oder eigene Werte)."""
        from .regelung import fein_standard

        rg = self.rg
        f = rg.setdefault("fein", fein_standard(rg.get("profil", "hk")))
        for k, v in fein_standard(rg.get("profil", "hk")).items():
            f.setdefault(k, v)
        rg.setdefault("profil", "hk")
        return f

    async def async_regelung_profil(self, profil: str) -> None:
        """Profil wählen: setzt alle Feinwerte auf dessen Startwerte („Benutzerdefiniert“ lässt sie stehen)."""
        from .regelung import PROFILE, fein_standard

        rg = self.rg
        if profil != "frei":
            rg["fein"] = fein_standard(profil)
        if rg.get("profil") != profil:
            rg["profil"] = profil
            logbook.async_log_entry(self.hass, "Wärmepumpe", f"Eigene Regelung: Profil „{PROFILE[profil]}“"
                                    + (" – Feineinstellung auf dessen Startwerte gesetzt" if profil != "frei" else ""), DOMAIN)
        self._store.async_delay_save(lambda: self.acc, 5)
        self.async_update_listeners()

    async def async_regelung_fein(self, key: str, value: float) -> None:
        """Ein Feinwert von Hand geändert → Profil „Benutzerdefiniert“."""
        from .regelung import FEIN

        f, alt = self.rg_fein, self.rg_fein.get(key)
        if alt == value:
            return
        f[key] = value
        self.rg["profil"] = "frei"
        name, unit = FEIN[key][0], FEIN[key][1]
        logbook.async_log_entry(self.hass, "Wärmepumpe", f"Eigene Regelung: {name} {alt:g} → {value:g} {unit} (Profil Benutzerdefiniert)", DOMAIN)
        self._store.async_delay_save(lambda: self.acc, 5)
        self.async_update_listeners()

    async def _forecast(self, now_ts: float) -> list[list[float]]:
        """Stundenprognose [[Zeit, °C], …] der gewählten Wetter-Entität (alle 30 min neu abgefragt)."""
        rg, ent = self.rg, self.entry.options.get(CONF_WEATHER)
        if not ent:
            return []
        if now_ts - rg.get("prog_ts", 0) < 1800 and rg.get("prog_ent") == ent:
            return rg.get("prog_fc", [])
        rg["prog_ts"], rg["prog_ent"] = now_ts, ent
        try:
            res = await self.hass.services.async_call("weather", "get_forecasts", {"type": "hourly"},
                                                      target={"entity_id": ent}, blocking=True, return_response=True)
            fc = []
            for f in (res or {}).get(ent, {}).get("forecast") or []:
                zeit = dt_util.parse_datetime(str(f.get("datetime")))
                if zeit is not None and f.get("temperature") is not None:
                    fc.append([zeit.timestamp(), float(f["temperature"])])
            rg["prog_fc"] = sorted(fc)[:48]
        except Exception:  # noqa: BLE001
            _LOGGER.debug("Wetterprognose nicht abrufbar", exc_info=True)
            rg["prog_fc"] = []
        return rg["prog_fc"]

    def seite_aus(self, page: str) -> bool:
        """Seite in den Optionen abgewählt (nur Seiten, die es beim Speichern schon gab)."""
        from .const import CONF_PAGES, CONF_PAGES_KNOWN, PAGES_V1

        pages = self.entry.options.get(CONF_PAGES)
        known = self.entry.options.get(CONF_PAGES_KNOWN) or PAGES_V1
        return pages is not None and page in known and page not in pages

    async def _regelung_aus(self, grund: str) -> bool:
        """Regelung ausschalten und P09 auf den Grundwert zurück (ohne Verbindung: später erneut versuchen)."""
        rg, p09, base = self.rg, self.p09(), self.rg.get("base")
        if p09 is None:
            return False
        if base is not None and abs(p09 - base) >= 0.05:
            await self.async_write(addr(9), int(round(base * 10)), wer="Regelung")
        rg["on"] = False
        self._store.async_delay_save(lambda: self.acc, 5)
        logbook.async_log_entry(self.hass, "Wärmepumpe", f"Eigene Regelung ausgeschaltet ({grund}): Heizkurve P09 zurück auf "
                                f"{(base if base is not None else p09):+.1f} K", DOMAIN)
        return True

    async def async_regelung_tick(self) -> None:
        """Alle 5 min: Bausteine rechnen, bei eingeschalteter Regelung P09 sanft nachführen (nie zwei gleichzeitig)."""
        lock = self.__dict__.setdefault("_rg_lock", asyncio.Lock())
        async with lock:
            await self._regelung_tick()

    async def _regelung_tick(self) -> None:
        from . import regelung as R

        rg, now_ts, now = self.rg, time.time(), dt_util.now()
        if rg.get("on") and self.seite_aus("regelung"):
            await self._regelung_aus("Seite „Regelung“ in den Optionen abgewählt")
        if rg.get("on") and not self.entry.options.get(CONF_ROOM_SENSORS) and not rg.get("ohne_fuehler"):
            p09, base = self.p09(), rg.get("base")
            if p09 is not None and base is not None:
                if abs(p09 - base) >= 0.05:
                    await self.async_write(addr(9), int(round(base * 10)), wer="Regelung")
                rg.update(ohne_fuehler=True, lern=0.0, lern_ts=time.time())
                logbook.async_log_entry(self.hass, "Wärmepumpe", "Eigene Regelung: keine Raumfühler mehr gewählt – "
                                        f"Heizkurve P09 zurück auf den Grundwert {base:+.1f} K, Regelung pausiert", DOMAIN)
        if self.entry.options.get(CONF_ROOM_SENSORS):
            rg.pop("ohne_fuehler", None)
        # Andere Raumfühler gewählt: Gelerntes passt nicht mehr zu ihnen → Raum-Nachführung neu beginnen
        fuehler = sorted(self.entry.options.get(CONF_ROOM_SENSORS) or [])
        if rg.get("fuehler") is not None and rg["fuehler"] != fuehler:
            rg.update(lern=0.0, lern_ts=now_ts, room_buf=[])
            logbook.async_log_entry(self.hass, "Wärmepumpe", "Eigene Regelung: andere Raumfühler gewählt, "
                                    "Raum-Nachführung beginnt neu bei 0 K", DOMAIN)
        rg["fuehler"] = fuehler
        # WP aus, nicht im Heizbetrieb oder nicht erreichbar: Raum-Nachführung einfrieren (z. B. nachts Heizen über
        # Pufferspeicher, Sommerpause). Nach einer Pause ab 30 min: Raumpuffer der Pause verwerfen und 2 h Anlauf,
        # bis die WP den Raum wieder warm hat – sonst gilt der ausgekühlte Raum sofort als „deutlich zu kalt“.
        # Heizgrenze P135 (Sommerabschaltung nach Heizkurve): darüber bleibt die WP „Ein/Heizen“, heizt aber nicht.
        # Pause ab Außen (WP-Fühler) ≥ P135; vorbei, sobald der Kompressor wieder im Heizbetrieb läuft oder es
        # 2 K unter P135 ist (die Wiedereinschalt-Schwelle P136 ist nicht geklärt).
        t4, hg = self.s(4360), self.s(addr(135))
        if t4 is not None and hg:
            if t4 >= hg:
                rg["heizgrenze"] = True
            elif rg.get("heizgrenze") and ((self.compressor_running and self.u(4612) == 2) or t4 < hg - 20):
                rg["heizgrenze"] = False
        heizt = self.u(REG_ON) == 1 and self.u(REG_MODE) in (2, 3) and not rg.get("heizgrenze")
        if not heizt:
            rg["pause_seit"] = rg.get("pause_seit") or now_ts
        elif rg.get("pause_seit"):
            if now_ts - rg["pause_seit"] >= R.PAUSE_MIN:
                rg["anlauf_bis"], rg["room_buf"] = now_ts + R.ANLAUF, []
            rg["pause_seit"] = None
        anlauf = heizt and now_ts < (rg.get("anlauf_bis") or 0)
        # Raum-Mittel der letzten 3 h (und 1 h) puffern, Steigung der WP-Heizkurve mitlernen
        room = self.room_now
        buf = [b for b in rg.get("room_buf", []) if now_ts - b[0] <= 3 * 3600]
        if room is not None:
            buf.append([now_ts, room])
        rg["room_buf"] = buf
        room3h = R.mean([b[1] for b in buf]) if buf else None
        std = [b[1] for b in buf if now_ts - b[0] <= 3600]
        room1h = R.mean(std)
        # Minimum der letzten Stunde, erst wenn der Puffer lang genug ist (nach Neustart nicht sofort absenken)
        fein = self.rg_fein
        warm = [b[1] for b in buf if now_ts - b[0] <= fein["warm_dauer"] * 60]
        room1h_min = min(warm) if warm and now_ts - buf[0][0] >= fein["warm_dauer"] * 60 - 600 else None
        t_wp, otc, p09 = self.s(4360), self.s(4389), self.p09()
        t_wp = None if t_wp is None else t_wp / 10
        if (t_wp is not None and otc is not None and p09 is not None and not self.nacht
                and (not rg.get("pts") or now_ts - rg["pts"][-1][2] >= 3600)):
            pts = rg.setdefault("pts", [])
            pts.append([t_wp, round(otc / 10 - p09, 1), now_ts])
            del pts[:-300]
        slope = R.steigung([[p[0], p[1]] for p in rg.get("pts", [])])
        p08 = self.s(addr(8))
        p08 = None if p08 is None else p08 / 10
        if p08 is not None:
            if rg.get("p08") is not None and abs(p08 - rg["p08"]) >= 0.05:
                self._kurve_geaendert(rg["p08"], p08, t_wp, "von Hand bzw. am Display")
            rg["p08"] = p08
        fc = await self._forecast(now_ts)
        kommend = [p[1] for p in fc if now_ts - 3600 <= p[0] <= now_ts + 24 * 3600]
        t_min = round(min(kommend), 1) if kommend else None
        prog, prog_jetzt, prog_mittel = R.prognose(fc, now_ts, fein["vorschau"], slope, fein["prog_gewicht"])
        grenze = rg.get("max", R.MAX_STANDARD)
        sb = [b for b in rg.get("sonne_buf", []) if now_ts - b[0] <= R.SONNE_MITTEL]
        sb.append([now_ts, R.sonnenkorrektur(t_wp, self.outdoor_ext, slope, grenze)])
        rg["sonne_buf"] = sb
        sonne = round(sum(b[1] for b in sb) / len(sb), 1)  # über 60 min geglättet (Wolken)
        st_total = self.u(REG_STARTS)
        starts = [s for s in rg.get("starts", []) if now_ts - s[0] <= R.TAKT_FENSTER]
        if st_total is not None:
            starts.append([now_ts, st_total])
        rg["starts"] = starts
        vor = R.vorladen(t_min, now.hour)
        tag, tag_jetzt, tag_mittel = (R.tagesgang(fc, now_ts, fein["tag_staerke"], fein["tag_max"], slope, room1h,
                                                  rg.get("soll", 22.0)) if rg.get("tag_on") else (0.0, None, None))
        self._tag_statistik(now_ts, now, t_wp)
        # Nachtmodus der WP: erreicht der Vorlauf sein Soll nicht (gedrosselt), nicht weiter hochlernen (sonst ist P09
        # morgens zu hoch). Defizit OTC − Vorlauf nur bei laufendem Kompressor, ohne Abtauung, Mittel 60 min.
        nacht = bool(self.nacht)
        vb = [b for b in rg.get("vl_buf", []) if now_ts - b[0] <= R.NACHT_VL_FENSTER]
        vl_now, otc_now0, st_now = self.s(4366), self.s(4389), self.u(_const.REG_STATUS)
        if (self.compressor_running and vl_now is not None and otc_now0 is not None
                and not (st_now or 0) & (1 << 4) and self.u(REG_MODE) in (2, 3)):
            vb.append([now_ts, round((otc_now0 - vl_now) / 10, 1)])
        rg["vl_buf"] = vb
        vl_defizit = round(R.mean([b[1] for b in vb]), 1) if vb else None
        sperre = R.nacht_sperre(nacht, vl_defizit)
        # Nachtabsenkung ausgleichen: die WP senkt im Nachtmodus ihr Soll fest um 2 K (gemessen 29.11.) → P09 so lange
        # um denselben Betrag anheben; die Raum-Nachführung lernt in dieser Zeit nicht.
        nacht_k = R.NACHT_AUSGLEICH if nacht and rg.get("nacht_ausgleich") else 0.0
        lern, lern_ts = R.clamp(rg.get("lern", 0.0), -grenze, grenze), rg.get("lern_ts", 0.0)
        self._raumfuehler_melden(now_ts)
        if rg.get("on") and not nacht_k and heizt and not anlauf and room is not None:
            lern, lern_ts = R.lern_schritt(lern, room3h, room1h, rg.get("soll", 22.0), now_ts, lern_ts, grenze,
                                             sonne + vor + prog, room1h_min, R.tag_fein(fein) if rg.get("tag_on") else fein,
                                             hoch_sperre=sperre)
            rg["lern"], rg["lern_ts"] = lern, lern_ts
            # Tagesmittel der Raum-Nachführung (nur im Heizbetrieb) für das Mitwandern des Grundwerts
            heute = now.date().isoformat()
            lt = rg.setdefault("lern_tage", [])
            if not lt or lt[-1][0] != heute:
                lt.append([heute, 0.0, 0])
                del lt[:-6]
            lt[-1][1], lt[-1][2] = round(lt[-1][1] + lern, 2), lt[-1][2] + 1
        if rg.get("on") and rg.get("wander_tag") != now.date().isoformat() and rg.get("base") is not None:
            rg["wander_tag"] = now.date().isoformat()
            schritt = R.grund_wandern(rg.get("lern_tage", []), rg["wander_tag"])
            neu_base = round(R.clamp(rg["base"] + schritt, R.P09_MIN, R.P09_MAX), 1)
            schritt = round(neu_base - rg["base"], 1)
            if schritt:
                alt_base, alt_lern = rg["base"], lern
                rg.setdefault("base_start", alt_base)
                rg["base"], rg["lern"] = neu_base, round(R.clamp(lern - schritt, -grenze, grenze), 1)
                lern = rg["lern"]
                for p in rg.get("kurve_pts", []):  # Lernpunkte für P08 auf den neuen Grundwert umrechnen
                    p[2] = round(p[2] - schritt, 2)
                rg["lern_tage"] = [t for t in rg.get("lern_tage", []) if t[0] == rg["wander_tag"]]
                logbook.async_log_entry(self.hass, "Wärmepumpe", f"Eigene Regelung: Raum-Nachführung stand {R.WANDER_TAGE} Tage "
                                        f"über ±{R.WANDER_AB:g} K – Grundwert P09 {alt_base:+.1f} → {neu_base:+.1f} K, Raum-Nachführung "
                                        f"{alt_lern:+.1f} → {lern:+.1f} K (P09 selbst bleibt gleich)", DOMAIN)
        if (rg.get("on") and room is not None and t_wp is not None and p09 is not None and self.s(addr(19)) == 1
                and heizt and not anlauf and not nacht):
            kp = [p for p in rg.get("kurve_pts", []) if now_ts - p[0] <= 7 * 86400]
            if not kp or now_ts - kp[-1][0] >= 3600:
                kp.append([now_ts, t_wp, lern, tag])
            rg["kurve_pts"] = kp
        if rg.get("on") and rg.get("kurve_lernen") and p08 is not None and now.hour >= R.KURVE_STUNDE \
                and rg.get("kurve_tag") != now.date().isoformat():
            lern = await self._kurve_lernen(p08, t_wp, now_ts, now)
            p08 = rg.get("p08", p08)
        grund = rg.get("base", p09 if p09 is not None else 0.0)
        target = R.ziel(grund, [lern, sonne, vor, prog, tag], grenze)
        if nacht_k:  # außerhalb der Grenze ± max. Verschiebung, sonst fehlt der Ausgleich gerade bei großer Verschiebung
            target = round(R.clamp(target + nacht_k, R.P09_MIN, R.P09_MAX), 1)
        info = {"raum_mittel": room, "raum_3h": room3h, "raum_1h": room1h, "raum_soll": rg.get("soll", 22.0), "aussen_wp": t_wp,
                "aussen_extern": self.outdoor_ext, "steigung": slope, "prognose_min": t_min, "grundwert": grund,
                "grundwert_start": rg.get("base_start"), "lern_tagesmittel": [[t[0], round(t[1] / t[2], 1)] for t in rg.get("lern_tage", []) if t[2]],
                "nacht": nacht, "nacht_dauerhaft": self.nacht_dauerhaft, "nacht_vl_defizit": vl_defizit, "nacht_sperre": sperre,
                "nacht_ausgleich": bool(rg.get("nacht_ausgleich")), "nacht_ausgleich_k": nacht_k,
                "raum": lern, "sonne": sonne, "vorladen": vor, "ziel": target, "p09": p09, "max": grenze,
                "prognose": prog, "prognose_jetzt": prog_jetzt, "prognose_mittel": prog_mittel, "wetter": self.entry.options.get(CONF_WEATHER),
                "profil": rg.get("profil", "hk"), "fein": dict(fein), "p08": p08,
                "tag": tag, "tag_on": bool(rg.get("tag_on")), "tag_jetzt": tag_jetzt, "tag_mittel": tag_mittel,
                "tag_hist": list(reversed(rg.get("tag_hist", [])[-10:])), "kurve_lernen": bool(rg.get("kurve_lernen")),
                "kurve": rg.get("kurve_info"), "kurve_punkte": len([p for p in rg.get("kurve_pts", [])
                                                                     if now_ts - p[0] <= R.KURVE_TAGE * 86400])}
        if not rg.get("on"):
            info["status"] = "aus – es wird nichts geschrieben"
        elif not self.entry.options.get(CONF_ROOM_SENSORS):
            info["status"] = "pausiert: keine Raumfühler gewählt – P09 steht auf dem Grundwert"
        elif self.s(addr(19)) != 1:
            info["status"] = "pausiert: Heizkurve der WP (P19) ist aus"
        elif rg.get("heizgrenze") and self.u(REG_ON) == 1:
            hg_txt = f"{hg / 10:.1f}".replace(".", ",") if hg else "?"
            info["status"] = (f"pausiert: Heizgrenze P135 ({hg_txt} °C) – WP heizt nicht, Raum-Nachführung eingefroren, "
                              f"Gelerntes bleibt ({lern:+.1f} K)")
        elif self.u(REG_ON) != 1 or self.u(REG_MODE) not in (2, 3):
            info["status"] = f"pausiert: WP aus oder nicht im Heizbetrieb – Raum-Nachführung eingefroren, Gelerntes bleibt ({lern:+.1f} K)"
        elif p09 is None:
            info["status"] = "pausiert: keine Verbindung zur WP"
        elif nacht_k != rg.get("nacht_k_aktiv", 0.0):
            try:
                if abs(target - p09) >= 0.05:
                    await self.async_write(addr(9), int(round(target * 10)), wer="Regelung")
                rg["write_ts"], rg["absenk_seit"], rg["nacht_k_aktiv"] = now_ts, None, nacht_k
                was = "beginnt" if nacht_k else "endet"
                info["status"] = f"aktiv – Nachtabsenkung ausgleichen {was}: P09 auf {target:+.1f} K gesetzt"
                logbook.async_log_entry(self.hass, "Wärmepumpe", f"Eigene Regelung: Nachtmodus der WP {was} – Heizkurve P09 "
                                        f"{p09:+.1f} → {target:+.1f} K (Ausgleich {nacht_k:+.1f} K)", DOMAIN)
            except Exception as err:  # noqa: BLE001
                info["status"] = f"Schreiben fehlgeschlagen: {err}"
        elif (gesperrt := R.takt_sperre(starts, now_ts, rg.get("takt_bis", 0.0)))[0]:
            rg["takt_bis"] = gesperrt[1]
            bis = dt_util.as_local(dt_util.utc_from_timestamp(gesperrt[1])).strftime("%H:%M")
            info["status"] = f"Takt-Schutz: viele Kompressorstarts – keine Änderung bis {bis}"
        elif R.schreiben(target, p09, now_ts, rg.get("write_ts", 0.0)):
            neu = R.schritt(target, p09)
            vl, otc_now = self.s(4366), self.s(4389)
            darf, rg["absenk_seit"] = R.absenkbremse(neu, p09, self.compressor_running, None if vl is None else vl / 10,
                                                     None if otc_now is None else otc_now / 10, rg.get("absenk_seit"), now_ts)
            if not darf:
                info["status"] = (f"Absenkbremse: Kompressor läuft, Vorlauf liegt über dem neuen Soll – "
                                  f"wartet mit dem Absenken auf {neu:+.1f} K (höchstens 60 min)")
            else:
                try:
                    await self.async_write(addr(9), int(round(neu * 10)), wer="Regelung")
                    rg["write_ts"], rg["absenk_seit"] = now_ts, None
                    info["status"] = f"aktiv – P09 auf {neu:+.1f} K gesetzt" + (f" (Ziel {target:+.1f} K, in Schritten)" if neu != target else "")
                    logbook.async_log_entry(self.hass, "Wärmepumpe", f"Eigene Regelung: Heizkurve P09 {p09:+.1f} → {neu:+.1f} K "
                                            f"(Raum {lern:+.1f}, Sonne {sonne:+.1f}, Prognose {prog:+.1f}, Vorladen {vor:+.1f}"
                                            + (f", Wärmste Stunden {tag:+.1f}" if rg.get("tag_on") else "") + ")", DOMAIN)
                except Exception as err:  # noqa: BLE001
                    info["status"] = f"Schreiben fehlgeschlagen: {err}"
        elif p09 is not None and abs(target - p09) >= R.SCHREIB_MIN:
            ab = dt_util.as_local(dt_util.utc_from_timestamp(rg.get("write_ts", 0.0) + R.SCHREIB_ABSTAND)).strftime("%H:%M")
            info["status"] = f"aktiv – wartet: nächste Änderung auf {target:+.1f} K ab {ab} (Parameter höchstens alle 30 min)"
        else:
            info["status"] = "aktiv – P09 passt (Abweichung unter 0,5 K)"
        if anlauf and rg.get("on") and str(info.get("status", "")).startswith(("aktiv", "Absenkbremse", "Takt")):
            bis = dt_util.as_local(dt_util.utc_from_timestamp(rg["anlauf_bis"])).strftime("%H:%M")
            info["status"] += f" · Anlauf nach Pause bis {bis}: Raum-Nachführung lernt noch nicht"
        rf_aus = self.raumfuehler()["aus"]
        if rg.get("on") and self.entry.options.get(CONF_ROOM_SENSORS) and room is None:
            info["status"] += (" · ⚠️ Kein Raumfühler liefert: " + ", ".join(f"{a['name']} {a['grund']} (seit {a['seit']})" for a in rf_aus)
                               + " – Raum-Nachführung eingefroren, P09 bleibt beim Gelernten")
        elif rg.get("on") and rf_aus:
            info["status"] += " · ⚠️ Raumfühler ausgefallen: " + ", ".join(a["name"] for a in rf_aus) + " – gerechnet wird mit den übrigen"
        info["raumfuehler_aus"] = rf_aus
        if nacht_k and rg.get("on") and str(info.get("status", "")).startswith(("aktiv", "Absenkbremse", "Takt")):
            if "Nachtabsenkung" not in info["status"]:
                info["status"] += f" · Nachtmodus: Absenkung der WP mit {nacht_k:+.1f} K ausgeglichen, Raum-Nachführung pausiert"
        elif nacht and rg.get("on") and str(info.get("status", "")).startswith(("aktiv", "Absenkbremse", "Takt")):
            info["status"] += (" · Nachtmodus: hebt nicht weiter an (Vorlauf erreicht sein Soll nicht)" if sperre
                               else " · Nachtmodus (Heizkurve lernen pausiert)")
        elif self.nacht_dauerhaft and rg.get("on") and str(info.get("status", "")).startswith(("aktiv", "Absenkbremse", "Takt")):
            info["status"] += " · Nachtmodus dauerhaft (P15 = P16): zählt als Normalbetrieb, die Regelung lernt normal"
        self.rg_info = info
        self.async_update_listeners()

    def _kurve_geaendert(self, alt: float, neu: float, aussen: float | None, wer: str) -> None:
        """P08 hat sich geändert: Raum-Nachführung um die Wirkung bei der aktuellen Außentemperatur gegensteuern.

        Sonst korrigieren Kurve und Raum-Nachführung doppelt (gesehen am 22.11.: P08 50 → 45 bei −3,3 K Abzug → zu kalt).
        Die gesammelten Lernpunkte werden auf die neue Kurve umgerechnet.
        """
        from . import regelung as R

        rg = self.rg
        if not rg.get("on") or aussen is None:
            logbook.async_log_entry(self.hass, "Wärmepumpe", f"Heizkurve P08 {alt:g} → {neu:g} °C ({wer})", DOMAIN)
            return
        grenze = rg.get("max", R.MAX_STANDARD)
        wirkung = R.kurve_wirkung(alt, neu, aussen)
        vorher = rg.get("lern", 0.0)
        rg["lern"] = round(R.clamp(vorher - wirkung, -grenze, grenze), 1)
        rg["lern_ts"], rg["write_ts"] = time.time(), 0.0  # neue Summe gleich schreiben dürfen
        rg["kurve_pts"] = [[p[0], p[1], round(p[2] - R.kurve_wirkung(alt, neu, p[1]), 2), *p[3:]] for p in rg.get("kurve_pts", [])]
        self._store.async_delay_save(lambda: self.acc, 5)
        logbook.async_log_entry(self.hass, "Wärmepumpe", f"Heizkurve P08 {alt:g} → {neu:g} °C ({wer}): Soll bei {aussen:g} °C außen "
                                f"{wirkung:+.1f} K – Raum-Nachführung {vorher:+.1f} → {rg['lern']:+.1f} K angepasst", DOMAIN)

    async def _kurve_lernen(self, p08: float, aussen: float | None, now_ts: float, now) -> float:
        """Einmal am Tag: Steigung der Heizkurve (P08) aus der Raum-Nachführung der letzten Tage nachstellen."""
        from . import regelung as R

        rg = self.rg
        rg["kurve_tag"] = now.date().isoformat()
        pts = [p for p in rg.get("kurve_pts", []) if now_ts - p[0] <= R.KURVE_TAGE * 86400]
        erg = R.p08_lernen(pts, p08)
        erg["zeit"] = now.strftime("%d.%m. %H:%M")
        rg["kurve_info"] = erg
        if erg["schritt"] and aussen is not None:
            neu = round(p08 + erg["schritt"], 1)
            try:
                await self.async_write(addr(8), int(round(neu * 10)), wer="Regelung")
            except Exception as err:  # noqa: BLE001
                erg["text"] += f" – Schreiben fehlgeschlagen: {err}"
                rg["kurve_tag"] = None  # beim nächsten Durchlauf erneut versuchen
            else:
                self._kurve_geaendert(p08, neu, aussen, f"gelernt: {erg['text']}")
                rg["p08"] = neu
        else:
            logbook.async_log_entry(self.hass, "Wärmepumpe", f"Heizkurve lernen: {erg['text']}", DOMAIN)
        self._store.async_delay_save(lambda: self.acc, 5)
        return rg.get("lern", 0.0)

    def _tag_statistik(self, now_ts: float, now, t_wp: float | None) -> None:
        """Je Tag: mittlere Außentemperatur (gesamt, während der Kompressor läuft, je erzeugter kWh Wärme), Laufzeit,
        Starts, Wärme, Strom, COP.

        Läuft immer mit (auch ohne „Wärmste Stunden“), damit es Vergleichstage gibt. Die WP schreibt die Wärme/den Strom
        der letzten Stunde erst einige Minuten nach Mitternacht in ihren Tageszähler und setzt ihn dann zurück. Ein Tag
        wird deshalb erst abgeschlossen, wenn der Zähler zurückgesetzt ist (spätestens 2 h nach Mitternacht).
        """
        rg, datum = self.rg, now.date().isoformat()
        w, strom = self.energy_today("waerme"), self.energy_today("strom")
        # Wärme-Gewichtung: Der Tageszähler wächst stundenweise. Ein Zuwachs gehört zu den Außentemperaturen seit dem
        # letzten Zuwachs – deren Mittel wird mit den kWh gewichtet.
        seg = rg.setdefault("tag_seg", {"t": 0.0, "n": 0, "w": None})
        if t_wp is not None:
            seg["t"] += t_wp
            seg["n"] += 1
        zuwachs = None
        if w is not None:
            if seg["w"] is not None and w != seg["w"]:
                if 0 < w - seg["w"] < 15 and seg["n"]:
                    zuwachs = (w - seg["w"], seg["t"] / seg["n"])
                seg.update(t=0.0, n=0)
            seg["w"] = w

        alt = rg.get("tag_alt")
        if alt:
            reset = w is not None and alt.get("waerme") is not None and w < alt["waerme"] - 0.5
            if reset or now_ts - alt["ende"] > 7200:
                self._tag_abschluss(alt)
                rg.pop("tag_alt", None)
            else:
                if w is not None:
                    alt["waerme"] = w
                if strom is not None:
                    alt["strom"] = strom
                if zuwachs:
                    alt["w_sum"] = alt.get("w_sum", 0.0) + zuwachs[0]
                    alt["w_t"] = alt.get("w_t", 0.0) + zuwachs[0] * zuwachs[1]
                zuwachs = None

        st = rg.get("tag_stat")
        if st and st.get("datum") != datum:
            if rg.get("tag_alt"):
                self._tag_abschluss(rg.pop("tag_alt"))
            st["ende"] = now_ts
            rg["tag_alt"] = st
            st = None
        if st is None:
            st = {"datum": datum, "n": 0, "sum_t": 0.0, "lauf_s": 0.0, "lauf_t": 0.0, "an": False, "zuletzt": now_ts}
        dt = min(max(now_ts - st.get("zuletzt", now_ts), 0), 600)
        st["zuletzt"] = now_ts
        if t_wp is not None:
            st["n"] += 1
            st["sum_t"] += t_wp
            if self.compressor_running:
                st["lauf_s"] += dt
                st["lauf_t"] += t_wp * dt
        if zuwachs and not rg.get("tag_alt"):
            st["w_sum"] = st.get("w_sum", 0.0) + zuwachs[0]
            st["w_t"] = st.get("w_t", 0.0) + zuwachs[0] * zuwachs[1]
        if (tot := self.u(REG_STARTS)) is not None:
            st.setdefault("st0", tot)
            st["st_end"] = tot
        if not rg.get("tag_alt"):  # solange der Vortag offen ist, gehören die Zählerstände noch ihm
            if w is not None:
                st["waerme"] = w
            if strom is not None:
                st["strom"] = strom
        st["an"] = st.get("an") or bool(rg.get("tag_on") and rg.get("on"))
        rg["tag_stat"] = st

    def _tag_abschluss(self, st: dict) -> None:
        if not st.get("n"):
            return
        cop = round(st["waerme"] / st["strom"], 2) if st.get("waerme") and st.get("strom") else None
        hist = self.rg.setdefault("tag_hist", [])
        hist.append({"datum": st["datum"][8:10] + "." + st["datum"][5:7] + ".", "an": st.get("an", False),
                     "aussen": round(st["sum_t"] / st["n"], 1),
                     "aussen_lauf": round(st["lauf_t"] / st["lauf_s"], 1) if st.get("lauf_s") else None,
                     "aussen_w": round(st["w_t"] / st["w_sum"], 1) if st.get("w_sum", 0) >= 1 else None,
                     "starts": (st["st_end"] - st["st0"]) if st.get("st0") is not None and st.get("st_end") is not None else None,
                     "laufzeit": round(st.get("lauf_s", 0) / 3600, 1), "waerme": st.get("waerme"), "strom": st.get("strom"), "cop": cop})
        del hist[:-60]

    async def async_tag_set(self, on: bool) -> None:
        rg = self.rg
        if bool(rg.get("tag_on")) != on:
            rg["tag_on"] = on
            logbook.async_log_entry(self.hass, "Wärmepumpe", "Wärmste Stunden nutzen " + ("eingeschaltet" if on else "ausgeschaltet"), DOMAIN)
            self._store.async_delay_save(lambda: self.acc, 5)
        await self.async_regelung_tick()

    async def async_nacht_ausgleich_set(self, on: bool) -> None:
        rg = self.rg
        if bool(rg.get("nacht_ausgleich")) != on:
            rg["nacht_ausgleich"] = on
            logbook.async_log_entry(self.hass, "Wärmepumpe", "Nachtabsenkung ausgleichen " + ("eingeschaltet" if on else "ausgeschaltet"), DOMAIN)
            self._store.async_delay_save(lambda: self.acc, 5)
        await self.async_regelung_tick()

    async def async_kurve_lernen_set(self, on: bool) -> None:
        rg = self.rg
        if bool(rg.get("kurve_lernen")) != on:
            rg["kurve_lernen"] = on
            logbook.async_log_entry(self.hass, "Wärmepumpe", "Heizkurve lernen (P08) " + ("eingeschaltet" if on else "ausgeschaltet"), DOMAIN)
            self._store.async_delay_save(lambda: self.acc, 5)
        self.async_update_listeners()

    async def async_regelung_set(self, on: bool) -> None:
        """Ein: aktuellen P09 als Grundwert merken. Aus: Grundwert zurückschreiben."""
        rg = self.rg
        if on and not rg.get("on"):
            rg.update(on=True, base=self.p09() if self.p09() is not None else 0.0, lern=0.0, lern_ts=time.time(), write_ts=0.0)
        elif not on and rg.get("on"):
            base = rg.get("base")
            rg["on"] = False
            if base is not None and self.p09() is not None and abs(self.p09() - base) >= 0.05:
                await self.async_write(addr(9), int(round(base * 10)), wer="Regelung")
                logbook.async_log_entry(self.hass, "Wärmepumpe", f"Eigene Regelung aus: Heizkurve P09 zurück auf {base:+.1f} K", DOMAIN)
        self._store.async_delay_save(lambda: self.acc, 5)
        await self.async_regelung_tick()

    # ------------------------------------------------------------ Modell / Werkseinstellungen
    @property
    def modell(self) -> str:
        from .params import MODELL_STANDARD, MODELLE

        m = self.entry.options.get(CONF_MODELL)
        return m if m in MODELLE else MODELL_STANDARD

    def werk(self, p: int):
        from .params import werk

        return werk(self.modell, p)

    @property
    def p45_max(self) -> int:
        """Höchste Frequenz, die die Übergangszeit für P45 schreiben darf: Werkswert des Modells (9 kW: 85 Hz)."""
        return int(self.werk(45) or 85)

    # ------------------------------------------------------------ Übergangszeit (P60/P45/P114, Technikerzugang)
    @property
    def uz(self) -> dict[str, Any]:
        from .uebergang import STUFEN, standard

        uz = self.acc.setdefault("uz", standard())
        for k, v in standard().items():
            uz.setdefault(k, v)
        mx = self.p45_max  # anderes Modell gewählt: Frequenzen nicht über dessen Werkswert
        for k in ["kalt_hz", "p45"] + [f"{s[0]}_hz" for s in STUFEN]:
            if isinstance(uz.get(k), (int, float)) and uz[k] > mx:
                uz[k] = mx
        return uz

    def uz_ist(self, key: str) -> int | None:
        """Aktueller Wert in der WP (Anzeige-Einheit, P60 in U/min)."""
        from .uebergang import WERTE

        p, f = next((w[1], w[4]) for w in WERTE if w[0] == key)
        v = self.s(addr(p))
        return None if v is None else v * f

    def _uz_log(self, text: str) -> None:
        self.uz["verlauf"] = ([{"zeit": dt_util.now().strftime("%d.%m. %H:%M"), "text": text}] + self.uz["verlauf"])[:100]
        logbook.async_log_entry(self.hass, "Wärmepumpe", f"Übergangszeit: {text}", DOMAIN, "sensor.wp_ubergangszeit_status")
        self._store.async_delay_save(lambda: self.acc, 5)

    async def _uz_apply(self, ziel: dict[str, int], grund: str, now_ts: float) -> list[str]:
        """Abweichende Werte schreiben und zurücklesen. Liefert die Werte, die (noch) nicht passen."""
        from .uebergang import FEHL_PAUSE, WERTE

        uz, offen = self.uz, []
        for key, p, name, unit, f, *_ in WERTE:
            soll, ist = ziel.get(key), self.uz_ist(key)
            if soll is None or ist is None or ist == soll:
                continue
            if now_ts - uz["fehl"].get(key, 0.0) < FEHL_PAUSE:
                offen.append(f"P{p}")
                continue
            try:
                await self.async_write(addr(p), int(round(soll / f)), wer="Übergangszeit")
            except Exception as err:  # noqa: BLE001
                uz["fehl"][key] = now_ts
                self._uz_log(f"P{p} {name} {ist:g} → {soll:g} {unit} fehlgeschlagen ({err})")
                offen.append(f"P{p}")
                continue
            neu = self.uz_ist(key)
            if neu == soll:
                uz["fehl"].pop(key, None)
                self._uz_log(f"P{p} {name} {ist:g} → {soll:g} {unit} ({grund})")
            else:
                uz["fehl"][key] = now_ts
                self._uz_log(f"P{p} {name}: WP hat {soll:g} {unit} nicht übernommen (liest {neu if neu is not None else '–'})")
                offen.append(f"P{p}")
        return offen

    async def async_uebergang_tick(self) -> None:
        """Alle 5 min: Außentemperatur mitteln, zwischen Übergangszeit und Normal umschalten, Werte nachziehen.

        Nie zwei Durchläufe gleichzeitig (Takt + Wertänderung), sonst wird doppelt geschrieben und protokolliert.
        """
        lock = self.__dict__.setdefault("_uz_lock", asyncio.Lock())
        async with lock:
            await self._uebergang_tick()

    async def _uebergang_tick(self) -> None:
        if self.uz["on"] and self.seite_aus("uebergang"):
            self.uz["on"] = False
            self._uz_log("ausgeschaltet, weil die Seite „Übergangszeit“ in den Optionen abgewählt wurde – Normalwerte zurück")
        from .regelung import mean
        from .uebergang import MITTEL, STUFEN, WERTE, aktiv_neu, aussen, stufe_hz, stufe_name, stufe_neu

        uz, now_ts = self.uz, time.time()
        t_wp = self.s(4360)
        t_wp = None if t_wp is None else t_wp / 10
        t, quelle = aussen(uz["fuehler"], self.outdoor_ext, t_wp)
        buf = [b for b in uz["t_buf"] if now_ts - b[0] <= MITTEL]
        if t is not None:
            buf.append([now_ts, t])
        uz["t_buf"] = buf
        t_mittel = mean([b[1] for b in buf])
        ist = {w[0]: self.uz_ist(w[0]) for w in WERTE}
        normal = uz["normal"]
        # Normalbetrieb: was in der WP steht, gilt (Änderung am Display/auf der Parameterseite wird als Normalwert übernommen)
        if not uz["aktiv"] and uz["fertig"]:
            for key, p, name, unit, *_ in WERTE:
                if key == "p45" and uz.get("stufe"):
                    continue  # P45 setzt gerade eine Kompressor-Stufe
                if ist[key] is not None and normal.get(key) != ist[key]:
                    if key in normal:
                        self._uz_log(f"Normalwert P{p} {name} in der WP geändert: {normal[key]:g} → {ist[key]:g} {unit} übernommen")
                    normal[key] = ist[key]
        info = {"aussen_mittel": t_mittel, "aussen_quelle": quelle, "aussen_wp": t_wp, "aussen_eigen": self.outdoor_ext,
                "ab": uz["ab"], "zurueck_unter": round(uz["ab"] - uz["hyst"], 1), "aktiv": uz["aktiv"], "ein": uz["on"],
                "ist": ist, "uebergang": {w[0]: uz[w[0]] for w in WERTE}, "normal": dict(normal), "verlauf": uz["verlauf"],
                "stufen_on": bool(uz.get("stufen_on")), "stufe": uz.get("stufe"), "stufe_name": stufe_name(uz, uz.get("stufe")),
                "stufen": [{"nr": i + 1, "ab": uz[f"{k}_ab"], "hz": uz[f"{k}_hz"]} for i, (k, _a, _h) in enumerate(STUFEN)],
                "kalt_hz": uz.get("kalt_hz")}
        if not uz["on"] and not uz["aktiv"] and uz["fertig"] and not uz.get("stufe"):
            info["status"] = "aus – es wird nichts geschrieben"
        elif not (self.entry.options.get(CONF_TECH_CODE) or "").strip():
            info["status"] = "pausiert: kein Techniker-Code in den Optionen hinterlegt"
        elif any(v is None for v in ist.values()):
            info["status"] = "pausiert: keine Verbindung zur WP"
        else:
            aktiv = uz["aktiv"]
            if uz["on"]:
                aktiv = aktiv_neu(aktiv, t_mittel, uz["ab"], uz["hyst"], now_ts, uz["seit"])
            else:
                aktiv = False  # ausgeschaltet, während die Übergangszeit galt → Normalwerte zurück
            nacht = bool(self.nacht)
            if nacht and aktiv and not uz["aktiv"]:
                aktiv = False  # Nachtmodus der WP: nicht nachts in die Übergangszeit (weniger Leistung) wechseln
                info["nacht_wartet"] = True
            if aktiv != uz["aktiv"]:
                uz.update(aktiv=aktiv, seit=now_ts, fertig=False, fehl={})
                if aktiv:
                    self._uz_log(f"Übergangszeit beginnt (außen {t_mittel:.1f} °C, Mittel 30 min ≥ {uz['ab']:.1f} °C)")
                elif not uz["on"]:
                    self._uz_log("ausgeschaltet – Normalwerte zurück")
                else:
                    self._uz_log(f"Übergangszeit endet (außen {t_mittel:.1f} °C < {uz['ab'] - uz['hyst']:.1f} °C) – Normalwerte zurück")
            stufe = None
            if uz["on"] and uz.get("stufen_on") and not aktiv:
                stufe = stufe_neu(uz.get("stufe"), t_mittel, uz, now_ts, uz.get("stufe_seit", 0.0))
                if nacht and stufe != uz.get("stufe") and stufe_hz(uz, stufe, normal) < stufe_hz(uz, uz.get("stufe"), normal):
                    stufe = uz.get("stufe")  # nachts nur zu mehr Hz wechseln, weniger erst nach dem Nachtfenster
                    info["nacht_wartet"] = True
            if stufe != uz.get("stufe"):
                self._uz_log(f"Kompressor: {stufe_name(uz, uz.get('stufe'))} → {stufe_name(uz, stufe)}"
                             + (f" (außen {t_mittel:.1f} °C)" if t_mittel is not None else ""))
                uz.update(stufe=stufe, stufe_seit=now_ts, fertig=False)
                uz["fehl"].pop("p45", None)
            ziel = {w[0]: uz[w[0]] for w in WERTE} if aktiv else dict(normal)
            grund = "Übergangszeit" if aktiv else "Normalwert"
            if stufe:
                ziel["p45"] = min(int(uz[f"{stufe}_hz"]), self.p45_max)
                grund = f"Kompressor-{stufe_name(uz, stufe)}"
            offen = await self._uz_apply(ziel, grund, now_ts)
            uz["fertig"] = not offen
            info["aktiv"], info["ist"] = aktiv, {w[0]: self.uz_ist(w[0]) for w in WERTE}
            was = "Übergangszeit aktiv" if aktiv else "Normalwerte"
            info["status"] = f"{was} – " + (f"noch offen: {', '.join(offen)}" if offen else "alle Werte passen")
            if stufe:
                info["status"] = f"Kompressor-{stufe_name(uz, stufe)} – " + (f"noch offen: {', '.join(offen)}" if offen else "alle Werte passen")
            if uz["on"] and not aktiv and t_mittel is not None:
                info["status"] += f" (Übergangszeit ab {uz['ab']:.1f} °C, jetzt {t_mittel:.1f} °C)"
            info["stufe"], info["stufe_name"] = stufe, stufe_name(uz, stufe)
            info["nacht"] = nacht
            if info.get("nacht_wartet"):
                info["status"] += " · Nachtmodus der WP: Wechsel zu weniger Leistung erst nach dem Nachtfenster"
        self.uz_info = info
        self._store.async_delay_save(lambda: self.acc, 5)
        self.async_update_listeners()

    async def async_uebergang_set(self, on: bool) -> None:
        """Ein nur mit in den Optionen hinterlegtem Techniker-Code. Aus geht immer (Normalwerte zurück)."""
        uz = self.uz
        if on and not uz["on"]:
            if not (self.entry.options.get(CONF_TECH_CODE) or "").strip():
                raise HomeAssistantError("Übergangszeit: zuerst in den Optionen der Integration den Techniker-Code hinterlegen.")
            if not uz["hinweis_ok"]:
                raise HomeAssistantError("Übergangszeit: zuerst den Warnhinweis auf der Seite „Übergangszeit“ lesen und bestätigen.")
            uz.update(on=True, seit=0.0)
            self._uz_log("eingeschaltet")
        elif not on and uz["on"]:
            uz["on"] = False
            if not uz["aktiv"]:
                self._uz_log("ausgeschaltet")
        await self.async_uebergang_tick()

    async def async_uz_stufen_set(self, on: bool) -> None:
        """Kompressor-Stufen ein/aus (ein nur mit Techniker-Code). Aus → P45 zurück auf den Normalwert."""
        uz = self.uz
        if on and not (self.entry.options.get(CONF_TECH_CODE) or "").strip():
            raise HomeAssistantError("Kompressor-Stufen: zuerst in den Optionen der Integration den Techniker-Code hinterlegen.")
        if bool(uz.get("stufen_on")) != on:
            uz.update(stufen_on=on, stufe_seit=0.0)
            self._uz_log("Kompressor-Stufen " + ("eingeschaltet" if on else "ausgeschaltet – P45 zurück auf den Normalwert"))
        await self.async_uebergang_tick()

    async def async_uebergang_wert(self, field: str, value: float) -> None:
        """Einstellung der Übergangszeit ändern (nur mit hinterlegtem Techniker-Code), sofort anwenden."""
        from .uebergang import WERTE

        if not (self.entry.options.get(CONF_TECH_CODE) or "").strip():
            raise HomeAssistantError("Übergangszeit: zuerst in den Optionen der Integration den Techniker-Code hinterlegen.")
        uz, namen = self.uz, {w[0]: (w[1], w[2], w[3]) for w in WERTE}
        value = int(value) if field.removeprefix("normal_") in namen else float(value)
        if field.startswith("normal_"):
            key = field.removeprefix("normal_")
            alt = uz["normal"].get(key)
            uz["normal"][key], uz["fertig"] = value, False  # erst schreiben, dann wieder aus der WP übernehmen
            p, name, unit = namen[key]
            self._uz_log(f"Normalwert P{p} {name} {alt if alt is not None else '–'} → {value:g} {unit} eingestellt")
        else:
            self._uz_einst.setdefault(field, uz.get(field))  # Wert vor der ersten von mehreren schnellen Änderungen
            uz[field] = value
            if self._uz_einst_cb:
                self._uz_einst_cb()
            self._uz_einst_cb = async_call_later(self.hass, 20, self._uz_einst_log)
        await self.async_uebergang_tick()

    async def async_uebergang_fuehler(self, wahl: str) -> None:
        """Außenfühler der Übergangszeit wählen; das 30-min-Mittel beginnt neu."""
        from .uebergang import FUEHLER

        if not (self.entry.options.get(CONF_TECH_CODE) or "").strip():
            raise HomeAssistantError("Übergangszeit: zuerst in den Optionen der Integration den Techniker-Code hinterlegen.")
        uz = self.uz
        if wahl != uz["fuehler"]:
            self._uz_log(f"Außenfühler {FUEHLER.get(uz['fuehler'], uz['fuehler'])} → {FUEHLER[wahl]}")
            uz.update(fuehler=wahl, t_buf=[])
        await self.async_uebergang_tick()

    @callback
    def _uz_einst_log(self, _now=None) -> None:
        """Einstellungen erst 20 s nach dem letzten Klick protokollieren – ein Eintrag je Wert statt einer je Klick."""
        from .uebergang import WERTE

        namen = {w[0]: (w[1], w[2], w[3]) for w in WERTE}
        self._uz_einst_cb = None
        for field, alt in self._uz_einst.items():
            neu = self.uz.get(field)
            if alt == neu:
                continue
            if field in namen:
                p, name, unit = namen[field]
                self._uz_log(f"Wert Übergangszeit P{p} {name} {alt:g} → {neu:g} {unit} eingestellt")
            elif field == "kalt_hz":
                self._uz_log(f"Kompressor unter der kältesten Stufe {alt:g} → {neu:g} Hz")
            elif field[:1] == "s" and field[1:2].isdigit():
                art = "ab" if field.endswith("_ab") else "Höchstfrequenz"
                self._uz_log(f"Kompressor-Stufe {field[1]} {art} {alt:g} → {neu:g} " + ("°C" if field.endswith("_ab") else "Hz"))
            else:
                self._uz_log(("Übergangszeit ab" if field == "ab" else "Hysterese") + f" {alt:g} → {neu:g} " + ("°C" if field == "ab" else "K"))
        self._uz_einst = {}

    def _track_days(self, now: datetime) -> None:
        """Je Tag Wärme der WP (Tageszähler) und Außentemperatur (Mittel) für den Heizwärmebedarf, 400 Tage."""
        dw = self.acc.setdefault("dw", {})
        day = now.strftime("%Y-%m-%d")
        e = dw.setdefault(day, [None, 0.0, 0])
        q, t = self.energy_today("waerme"), self.outdoor_ext
        if t is None and self.s(4360) is not None:
            t = self.s(4360) / 10
        if q is not None:
            e[0] = q
        if t is not None:
            e[1], e[2] = round(e[1] + t, 1), e[2] + 1
        for k in sorted(dw)[:-400]:
            del dw[k]

    def heat_demand(self) -> dict[str, Any]:
        from .einsparung import heat_demand

        return heat_demand(self.acc.get("dw") or {}, self.prices, dt_util.now().strftime("%Y-%m-%d"))

    @property
    def prices(self) -> dict[str, float]:
        from .einsparung import DEFAULTS

        return {**DEFAULTS, **(self.acc.get("preise") or {})}

    def set_price(self, key: str, value: float) -> None:
        from .einsparung import linked

        self.acc.setdefault("preise", {}).update(linked(key, value, self.prices))
        self._store.async_delay_save(lambda: self.acc, 5)  # Eingaben sofort sichern
        self.async_update_listeners()

    def savings(self) -> dict[str, Any]:
        from .einsparung import tables

        return tables(self.acc.get("ledger") or {}, self.acc.get("gl") or {}, self.prices)

    def source_days(self) -> dict[str, dict[str, float]]:
        """WP-Strom je Tag nach Herkunft (kWh), letzte 40 Tage."""
        return {d: {"pv": round(max(m - g - b, 0), 2), "akku": round(b, 2), "netz": round(g, 2)}
                for d, (m, g, b) in sorted((self.acc.get("gd") or {}).items())}

    # ------------------------------------------------------------ Netzanteil des WP-Stroms
    @property
    def grid_sensor(self) -> str | list[str] | None:
        return self.entry.options.get(CONF_GRID_SENSOR) or None

    @property
    def battery_sensor(self) -> str | list[str] | None:
        return self.entry.options.get(CONF_BATTERY_SENSOR) or None

    @property
    def pv_sensor(self) -> str | list[str] | None:
        """PV-Leistung (eine oder mehrere Entitäten, addiert); gesetzt = anteilige Aufteilung Netz/Akku/PV."""
        return self.entry.options.get(_const.CONF_PV_SENSOR) or None

    def _grid_signed(self) -> float | None:
        """Netzleistung des Hauses in W (+ = Bezug, − = Einspeisung); mehrere Phasen addiert."""
        return self._power_w(self.grid_sensor)

    def _batt_signed(self) -> float:
        """Akkuleistung in W, + = Laden (Option „zählt umgekehrt“ berücksichtigt); ohne Akku-Sensor 0."""
        w = self._power_w(self.battery_sensor)
        if w is None:
            return 0.0
        return -w if self.entry.options.get(CONF_BATTERY_INVERT) else w

    def _pv_w(self) -> float | None:
        if not self.pv_sensor:
            return None
        w = self._power_w(self.pv_sensor)
        return None if w is None else max(w, 0.0)

    def _power_w(self, entity_id: str | list[str] | None) -> float | None:
        """Leistung in W; bei mehreren Entitäten (Phasen) die Summe."""
        if isinstance(entity_id, list):
            vals = [self._power_w(e) for e in entity_id]
            return None if not vals or None in vals else sum(vals)
        st = self.hass.states.get(entity_id) if entity_id else None
        try:
            w = float(st.state)
        except (AttributeError, TypeError, ValueError):
            return None
        if st.attributes.get("unit_of_measurement") == "kW":
            w *= 1000
        return w

    def _grid_w(self) -> float | None:
        w = self._power_w(self.grid_sensor)
        return None if w is None else max(w, 0.0)

    def _batt_w(self) -> float:
        """Entladeleistung des Akkus in W (Standard wie Victron: − = Entladen); ohne Akku-Sensor 0."""
        w = self._power_w(self.battery_sensor)
        if w is None:
            return 0.0
        return max(w if self.entry.options.get(CONF_BATTERY_INVERT) else -w, 0.0)

    def add_grid(self, now: datetime, meas: float, grid: float, batt: float = 0.0) -> None:
        for p in ("day", "week", "month", "year"):
            key = period_key(p, now)
            if self.acc.get(f"g_{p}_key") != key:
                self.acc[f"g_{p}_key"], self.acc[f"g_{p}_m"], self.acc[f"g_{p}_g"] = key, 0.0, 0.0
                self.acc[f"g_{p}_b"] = 0.0
            self.acc[f"g_{p}_m"] = round(self.acc[f"g_{p}_m"] + meas, 3)
            self.acc[f"g_{p}_g"] = round(self.acc[f"g_{p}_g"] + grid, 3)
            self.acc[f"g_{p}_b"] = round(self.acc.get(f"g_{p}_b", 0.0) + batt, 3)
        # je Monat für die Einsparungsseite: [gemessen, Netz, Akku]
        bk = self.acc.setdefault("gl", {}).setdefault(now.strftime("%Y-%m"), [0.0, 0.0, 0.0])
        bk[0], bk[1], bk[2] = round(bk[0] + meas, 3), round(bk[1] + grid, 3), round(bk[2] + batt, 3)
        # je Tag für die PV-Seite (nur die letzten 40 Tage)
        gd = self.acc.setdefault("gd", {})
        bd = gd.setdefault(now.strftime("%Y-%m-%d"), [0.0, 0.0, 0.0])
        bd[0], bd[1], bd[2] = round(bd[0] + meas, 3), round(bd[1] + grid, 3), round(bd[2] + batt, 3)
        for k in sorted(gd)[:-40]:
            del gd[k]

    def _track_grid(self, now: datetime, ts: float, running: bool | None) -> None:
        """WP-Strom auf Netz, Akku und PV aufteilen.

        Die WP zählt ihren Strom in 0,1-kWh-Schritten. Jeder Schritt wird über die Zeit seit dem
        letzten Schritt verteilt (gewichtet nach Kompressorlaufzeit) und mit dem in dieser Zeit
        gemessenen Netzbezug verglichen: Netzanteil = min(WP-Strom, Netzbezug). Vom Rest stammt
        min(Rest, Akku-Entladung) aus dem Akku, was dann noch übrig ist, aus PV. Annahme: Netzbezug
        wird zuerst der WP zugerechnet, danach der Akku (PV-Anteil eher zu niedrig). Mit PV-Sensor
        anteilig wie das ganze Haus (quellen_teilen).
        """
        if not self.grid_sensor:
            return
        dt = 0.0 if self._g_ts is None else min(ts - self._g_ts, 120)
        self._g_ts = ts
        if dt > 0:
            self._gbuf.append((dt, bool(running), self._grid_signed(), self._batt_signed(), self._pv_w()))
            del self._gbuf[:-1500]
        src = self.energy_today("strom")
        if src is None:
            return
        quelle = "x" if self.ext("strom") else "wp"
        ef = round(self._ef("strom"), 4) if quelle == "wp" else None
        if self.acc.get("g_src", "wp") != quelle or self.acc.get("g_ef", ef) != ef:
            self.acc["g_src"] = quelle
            self.acc.pop("g_last", None)
        self.acc["g_ef"] = ef
        last = self.acc.get("g_last")
        self.acc["g_last"] = src
        if last is None:
            self._gbuf.clear()
            return
        delta = src - last if src >= last else src
        if delta <= 0:
            return
        buf = [b for b in self._gbuf if b[2] is not None]
        self._gbuf.clear()
        if not buf:
            share, bshare = self.grid_share("day"), self.battery_share("day")
            if share is None:
                return
            self.add_grid(now, delta, delta * share, delta * (bshare or 0.0))
            return
        weights = [d * (1.0 if r else 0.05) for d, r, *_ in buf]
        tot = sum(weights)
        grid = batt = 0.0
        for (d, _r, w, b, pv), wt in zip(buf, weights):
            g, bt = quellen_teilen(delta * wt / tot, d, w, b, pv)
            grid += g
            batt += bt
        grid = min(grid, delta)
        self.add_grid(now, delta, grid, min(batt, delta - grid))

    def grid_share(self, p: str) -> float | None:
        """Anteil des WP-Stroms aus dem Netz (0..1) in der Periode."""
        if self.acc.get(f"g_{p}_key") != period_key(p, dt_util.now()):
            return None
        m = self.acc.get(f"g_{p}_m") or 0
        return None if m < 0.05 else self.acc[f"g_{p}_g"] / m

    def battery_share(self, p: str) -> float | None:
        """Anteil des WP-Stroms aus dem Akku (0..1) in der Periode."""
        if self.acc.get(f"g_{p}_key") != period_key(p, dt_util.now()):
            return None
        m = self.acc.get(f"g_{p}_m") or 0
        return None if m < 0.05 else (self.acc.get(f"g_{p}_b") or 0.0) / m

    def source_kwh(self, p: str, src: str) -> float | None:
        """Gemessener WP-Strom der Periode nach Herkunft: "netz", "akku" oder "pv" (ohne Akku-Sensor: PV+Akku)."""
        if self.acc.get(f"g_{p}_key") != period_key(p, dt_util.now()):
            return 0.0  # neue Periode, noch kein WP-Strom gezählt
        m, g, b = (self.acc.get(f"g_{p}_{k}") or 0.0 for k in ("m", "g", "b"))
        return round({"netz": g, "akku": b, "pv": max(m - g - b, 0.0)}[src], 2)

    def starts(self, name: str) -> int | None:
        total = self.u(REG_STARTS)
        if total is None or f"st_{name}_base" not in self.acc:
            return None
        return max(total - self.acc[f"st_{name}_base"], 0)

    def starts_24h(self) -> int | None:
        total = self.u(REG_STARTS)
        samples = self.acc.get("samples") or []
        if total is None or not samples:
            return None
        return max(total - samples[0][1], 0)

    def init_abtau(self, day_base: float | None, ago: float | None) -> None:
        """Erster Start mit Abtau-Zählung: Zählerstände zu Tagesbeginn und vor 24 h aus dem Recorder übernehmen."""
        if day_base is not None:
            self.acc.update(ab_day_key=period_key("day", dt_util.now()), ab_day_base=day_base)
        if ago is not None:
            self.acc.setdefault("ab_samples", [[time.time() - 86400, ago]])

    def abtau_heute(self) -> int | None:
        total = self.u(REG_DEFROSTS)
        if total is None or "ab_day_base" not in self.acc:
            return None
        return max(int(total - self.acc["ab_day_base"]), 0)

    def abtau_24h(self) -> int | None:
        total = self.u(REG_DEFROSTS)
        samples = self.acc.get("ab_samples") or []
        if total is None or not samples:
            return None
        return max(int(total - samples[0][1]), 0)

    def runtime_today_h(self) -> float:
        return round(self.acc.get("run_s", 0.0) / 3600, 2)

    # ------------------------------------------------------------ Meldungen
    def _notify(self, title: str, message: str, data: dict | None = None) -> None:
        svc = (self.entry.options.get(CONF_NOTIFY) or "").strip()
        if not svc or "." not in svc:
            return
        domain, service = svc.split(".", 1)
        payload = {"title": title, "message": message}
        if data:
            payload["data"] = data
        self.hass.async_create_task(
            self.hass.services.async_call(domain, service, payload, blocking=False)
        )

    def r290_grenze(self) -> float | None:
        """Alarmgrenze der WP für die Kältemittel-Konzentration in % (0 = keine Überwachung)."""
        g = self.u(REG_R290_GRENZE)
        return None if g is None else g / 10

    def r290_konz(self) -> float | None:
        """Kältemittel-Konzentration in %, None ohne aktive Überwachung (Grenze 0) oder bei unplausiblem Wert."""
        k, g = self.u(REG_R290_KONZ), self.r290_grenze()
        if k is None or not g or k > 1000:
            return None
        return k / 10

    def _check_faults(self) -> None:
        cur = self.fault_list()
        if cur is None:
            return
        prev, self.faults = self.faults, cur
        if prev is not None:
            new = [f for f in cur if f not in prev]
            if new:
                stamp = dt_util.now().strftime("%d.%m.%Y %H:%M")
                self.hass.bus.async_fire(f"{DOMAIN}_stoerung", {"fehler": new, "alle": cur})
                hints = self.fault_hints(cur)
                text = f"Aktive Fehler ({stamp}):\n" + "\n".join(f"- **{f}**" + (f" – {hints[f]}" if f in hints else "") for f in cur)
                persistent_notification.async_create(self.hass, text, "Wärmepumpe: Störung", "avarma_fehler")
                self._notify("⚠️ Wärmepumpe: Störung", ", ".join(cur),
                             {"push": {"interruption-level": "time-sensitive"}, "url": "/waermepumpe/fehler"})
        # Alarm nur, wenn die WP selbst ihn meldet (4619, E51) oder die Konzentration ihre eigene Alarmgrenze erreicht.
        # Ohne Gassensor (Alarmgrenze 0) liefert 4617 je nach Firmware 0 oder Rauschen (ab 15.25 z. B. 157 %).
        konz, grenze = self.r290_konz(), self.r290_grenze()
        r290 = (bool(self.u(REG_R290_ALARM)) or any(f.startswith("E51") for f in cur)
                or (konz is not None and grenze and konz >= grenze))
        if r290 and not self._r290_was:
            k = "–" if konz is None else f"{konz:.1f}"
            persistent_notification.async_create(
                self.hass,
                f"Die Wärmepumpe meldet Kältemittel (R290/Propan) – Konzentration {k} %, Fehler: {', '.join(cur) or 'keine'}. "
                "Keine Zündquellen, Bereich lüften, WP stromlos schalten, Fachbetrieb rufen.",
                "⚠️ WÄRMEPUMPE: KÄLTEMITTEL-ALARM", "avarma_r290")
            self._notify("⚠️ Wärmepumpe: Kältemittel-ALARM",
                         f"R290-Leck gemeldet ({k} %). Keine Zündquellen, lüften, WP stromlos, Fachbetrieb rufen.",
                         {"push": {"sound": {"name": "default", "critical": 1, "volume": 1.0}, "interruption-level": "critical"}})
        self._r290_was = r290

    # ------------------------------------------------------------ Code-Freigabe
    @property
    def user_unlocked(self) -> bool:
        return time.monotonic() < self.unlock_user_until

    @property
    def tech_unlocked(self) -> bool:
        return time.monotonic() < self.unlock_tech_until

    def enter_code(self, code: str) -> str:
        code = (code or "").strip()
        tech = (self.entry.options.get(CONF_TECH_CODE) or "").strip()
        until = time.monotonic() + UNLOCK_MINUTES * 60
        if tech and code == tech:
            self.unlock_tech_until = self.unlock_user_until = until
            level = "techniker"
        elif code == USER_CODE:
            self.unlock_user_until = until
            level = "benutzer"
        else:
            raise HomeAssistantError("Wärmepumpe: Falscher Code.")
        self._schedule_relock()
        self.async_update_listeners()
        return level

    def unlock_user(self) -> None:
        """Benutzer-Freigabe per Schalter (Code 99 steht ohnehin in der Anleitung)."""
        self.unlock_user_until = time.monotonic() + UNLOCK_MINUTES * 60
        self._schedule_relock()
        self.async_update_listeners()

    def unlock_tech_switch(self) -> None:
        """Techniker-Freigabe per Schalter – nur wenn in den Optionen erlaubt und ein Code hinterlegt ist."""
        o = self.entry.options
        if not (o.get(CONF_TECH_SWITCH) and (o.get(CONF_TECH_CODE) or "").strip()):
            raise HomeAssistantError("Techniker-Freigabe nur über „WP Code eingeben“ mit dem Techniker-Code "
                                     "(oder in den Optionen der Integration „per Schalter erlauben“ aktivieren).")
        self.unlock_tech_until = self.unlock_user_until = time.monotonic() + UNLOCK_MINUTES * 60
        self._schedule_relock()
        self.async_update_listeners()

    def lock(self, tech_only: bool = False) -> None:
        self.unlock_tech_until = 0.0
        if not tech_only:
            self.unlock_user_until = 0.0
        self.async_update_listeners()

    def _schedule_relock(self) -> None:
        if self._unlock_cb:
            self._unlock_cb()

        @callback
        def _relock(_now) -> None:
            self._unlock_cb = None
            self.async_update_listeners()

        self._unlock_cb = async_call_later(self.hass, UNLOCK_MINUTES * 60 + 1, _relock)

    def check_unlocked(self, level: str, what: str) -> None:
        if level == "T" and not self.tech_unlocked:
            raise HomeAssistantError(f"{what} wurde NICHT geändert. Zuerst den Techniker-Code eingeben.")
        if level == "U" and not self.user_unlocked:
            raise HomeAssistantError(f"{what} wurde NICHT geändert. Zuerst den Benutzer-Code (99) oder Techniker-Code eingeben.")

    async def async_shutdown_store(self) -> None:
        if self._unlock_cb:
            self._unlock_cb()
        if self._uz_einst_cb:
            self._uz_einst_cb()
            self._uz_einst_log()
        await self._store.async_save(self.acc)
