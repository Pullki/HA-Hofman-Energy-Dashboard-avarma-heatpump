"""Sensoren der Avarma-Wärmepumpe."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

from homeassistant.components.sensor import SensorDeviceClass, SensorEntity, SensorStateClass
from homeassistant.config_entries import ConfigEntry
from homeassistant.const import EntityCategory
from homeassistant.core import HomeAssistant
from homeassistant.helpers.entity_platform import AddEntitiesCallback
from homeassistant.util import dt as dt_util

from homeassistant.util import slugify

from .const import BETRIEB, CONF_OUTDOOR_SENSOR, CONF_ROOM_SENSORS, DOMAIN, MODES_SHORT, REG_R290_KONZ
from .coordinator import AvarmaCoordinator, period_key
from .entity import AvarmaEntity
from .params import P, addr, id_name
from .eev_regler import get_eev_state

T, F, V, A, H = (SensorDeviceClass.TEMPERATURE, SensorDeviceClass.FREQUENCY, SensorDeviceClass.VOLTAGE,
                 SensorDeviceClass.CURRENT, SensorDeviceClass.DURATION)
# (Register, Schlüssel, Name, signed, Faktor, Einheit, Nachkommastellen, device_class, diagnostisch)
LIVE = [
    (4360, "aussen", "Außentemperatur", 1, 0.1, "°C", 1, T, 0),
    (4366, "vorlauf", "Vorlauf TOut", 1, 0.1, "°C", 1, T, 0),
    (4365, "ruecklauf", "Rücklauf TIn", 1, 0.1, "°C", 1, T, 0),
    (4358, "lamelle", "Verdampfer Tc", 1, 0.1, "°C", 1, T, 0),
    (4359, "heissgas", "Heißgas Td", 1, 0.1, "°C", 1, T, 0),
    (4361, "sauggas", "Sauggas Ts", 1, 0.1, "°C", 1, T, 0),
    (4362, "evi_ein", "EVI Eintritt", 1, 0.1, "°C", 1, T, 0),
    (4363, "evi_aus", "EVI Austritt", 1, 0.1, "°C", 1, T, 0),
    (4384, "raum_t2", "Raumtemperatur T2", 1, 0.1, "°C", 1, T, 0),
    (4380, "ipm", "IPM Temperatur", 1, 1, "°C", 0, T, 0),
    (4369, "diff_hk", "Temperaturdifferenz Hauptkreis", 1, 0.1, "K", 1, None, 0),
    (4373, "freq_ist", "Kompressor Frequenz", 0, 1, "Hz", 0, F, 0),
    (4378, "freq_soll", "Kompressor Frequenz Soll", 0, 1, "Hz", 0, F, 0),
    (4379, "strom", "Kompressor Strom", 0, 0.1, "A", 1, A, 0),
    (4374, "luefter", "Lüfter Drehzahl", 0, 1, "rpm", 0, None, 0),
    (4376, "eev", "EEV Schritte", 0, 1, "P", 0, None, 0),
    (4368, "durchfluss", "Durchfluss Q", 0, 0.1, "L/min", 1, None, 0),
    (4611, "pumpe", "Pumpe C1 Leistung", 0, 1, "%", 0, None, 0),
    (4371, "hochdruck", "Hochdruck Pd", 0, 0.01, "MPa", 2, None, 0),
    (4372, "niederdruck", "Niederdruck Ps", 0, 0.01, "MPa", 2, None, 0),
    (4381, "netzspannung", "Netzspannung", 0, 1, "V", 0, V, 0),
    (4367, "tdhw", "Warmwasser TDHW", 1, 0.1, "°C", 1, T, 0),
    (4364, "ty", "Ty Kältemittel flüssig", 1, 0.1, "°C", 1, T, 0),
    (4098, "vl_soll", "Vorlauf Soll (P2)", 0, 1, "°C", 0, T, 0),
    (4099, "kuehl_soll", "Kühlen Soll", 0, 1, "°C", 0, T, 0),
    (4100, "ww_soll", "Warmwasser Soll", 0, 1, "°C", 0, T, 0),
    (4101, "raum_soll", "Raum Soll", 0, 1, "°C", 0, T, 0),
    (4354, "status_roh", "Betriebsstatus (roh)", 0, 1, None, 0, None, 1),
    (4390, "fehler0", "Fehlerregister 0", 0, 1, None, 0, None, 1),
    (4391, "fehler1", "Fehlerregister 1", 0, 1, None, 0, None, 1),
    (4387, "freqlimit", "Frequenzbegrenzung (Bits)", 0, 1, None, 0, None, 1),
    (4609, "oelrueck", "Ölrückführung (roh)", 0, 1, None, 0, None, 1),
    (4610, "betriebsstd", "Kompressor Betriebsstunden", 0, 1, "h", 0, H, 0),
    (4612, "modus_roh", "Betriebsmodus (roh)", 0, 1, None, 0, None, 1),
    (4613, "abtau_anz", "Abtauvorgänge", 0, 1, None, 0, None, 0),
    (6666, "abtau_gesperrt", "Abtauung gesperrt (roh)", 0, 1, None, 0, None, 1),
    (4096, "ein_aus", "Ein/Aus (roh)", 0, 1, None, 0, None, 1),
    (4097, "modus_wahl", "Modus Wahl (roh)", 0, 1, None, 0, None, 1),
    (4103, "abtau_erzw", "Abtauung erzwungen (roh)", 0, 1, None, 0, None, 1),
    (4370, "evi_diff", "EVI Temperaturdifferenz", 1, 0.1, "K", 1, None, 0),
    (4375, "luefter2", "Lüfter 2 Drehzahl", 0, 1, "rpm", 0, None, 0),
    (4377, "evi_eev", "EVI-EEV Schritte", 0, 1, "P", 0, None, 0),
    (4382, "dc_spannung", "DC-Zwischenkreis Spannung", 0, 1, "V", 0, V, 0),
    (4383, "t6", "T6 Fühler", 1, 0.1, "°C", 1, T, 0),
    (4385, "verdampfer_temp", "Verdampfungstemperatur", 1, 0.1, "°C", 1, T, 0),
    (4386, "kondensator_temp", "Kondensationstemperatur", 1, 0.1, "°C", 1, T, 0),
    (4388, "soll_ww_calc", "Berechnete Soll-Temp. 1", 1, 0.1, "°C", 1, T, 0),
    (4389, "otc", "Heizkurven-Soll OTC", 1, 0.1, "°C", 1, T, 0),
    (4355, "ausgaenge", "Ausgänge (Bits)", 0, 1, None, 0, None, 1),
    (4356, "eingaenge", "Schalteingänge (Bits)", 0, 1, None, 0, None, 1),
    (4392, "fehler2", "Fehlerregister 2", 0, 1, None, 0, None, 1),
    (4393, "fehler3", "Fehlerregister 3", 0, 1, None, 0, None, 1),
    (4394, "fehler_drv0", "Treiber-Fehler 0", 0, 1, None, 0, None, 1),
    (4395, "fehler_drv1", "Treiber-Fehler 1", 0, 1, None, 0, None, 1),
    (4396, "fehler_drv2", "Treiber-Fehler 2", 0, 1, None, 0, None, 1),
    (4397, "pumpe_pwm", "Pumpe C1 PWM-Ausgang", 0, 1, None, 0, None, 1),
    (4398, "phasenstrom", "Kompressor Phasenstrom", 0, 0.1, "A", 1, A, 0),
    (4608, "starts_wp", "Kompressor-Starts gesamt", 0, 1, "Starts", 0, None, 0),
    (4614, "pumpe_c2", "Pumpe C2 Leistung", 0, 1, "%", 0, None, 0),
    (4615, "sw_pcb", "Software Platine", 0, 1, None, 0, None, 1),
    (4616, "sw_hmi", "Software Display", 0, 1, None, 0, None, 1),
    (4617, "r290_konz", "Kältemittel-Konzentration", 0, 0.1, "%", 1, None, 0),
    (4618, "r290_grenze", "Kältemittel-Alarmgrenze", 0, 0.1, "%", 1, None, 1),
    (4619, "r290_alarm", "Kältemittel-Alarm (roh)", 0, 1, None, 0, None, 1),
    (4106, "uhr_datum", "Uhr Monat/Tag (roh)", 0, 1, None, 0, None, 1),
    (4107, "uhr_zeit", "Uhr Stunde/Minute (roh)", 0, 1, None, 0, None, 1),
    (5251, "e_ren_m", "Energie erneuerbar Monat (roh)", 0, 0.1, "kWh", 1, None, 1),
] + [(4628 + i, f"hist{i}", f"Fehlerspeicher {i + 1}", 0, 1, None, 0, None, 1) for i in range(8)]
NAN_REGS = {4362, 4363, 4364, 4367, 4384}
LIVE_P = {2, 3, 4, 5}
NOT_MEASUREMENT = {"betriebsstd"}


class RegisterSensor(AvarmaEntity, SensorEntity):
    def __init__(self, c, key, name, reg, signed, scale, unit, prec, dclass, diag, state_class=None) -> None:
        super().__init__(c, key, name)
        self.reg, self.signed, self.scale = reg, signed, scale
        self._attr_native_unit_of_measurement = unit
        self._attr_suggested_display_precision = prec
        self._attr_device_class = dclass
        if diag:
            self._attr_entity_category = EntityCategory.DIAGNOSTIC
        self._attr_state_class = state_class

    @property
    def native_value(self):
        if self.reg == REG_R290_KONZ:
            return self.coordinator.r290_konz()
        raw = self.coordinator.s(self.reg) if self.signed else self.coordinator.u(self.reg)
        if raw is None or (self.reg in NAN_REGS and raw == -32768):
            return None
        v = raw * self.scale
        return round(v, 2) if self.scale != 1 else int(v)

    @property
    def extra_state_attributes(self):
        if self.reg != REG_R290_KONZ:
            return None
            c = self.coordinator
            return {"roh": c.u(REG_R290_KONZ), "alarmgrenze": c.r290_grenze(),
                    "hinweis": "Nur gültig, wenn die WP eine Alarmgrenze meldet. Ohne Gassensor (Grenze 0) ist der Wert Rauschen und wird nicht angezeigt."}



class CalcSensor(AvarmaEntity, SensorEntity):
    def __init__(self, c, key, name, fn: Callable[[AvarmaCoordinator], Any], unit=None, dclass=None,
                 sclass=None, icon=None, attrs: Callable[[AvarmaCoordinator], dict] | None = None, prec=None) -> None:
        super().__init__(c, key, name)
        self.fn, self.attrs_fn = fn, attrs
        self._attr_native_unit_of_measurement = unit
        self._attr_device_class = dclass
        self._attr_state_class = sclass
        self._attr_suggested_display_precision = prec
        if icon:
            self._attr_icon = icon

    @property
    def native_value(self):
        try:
            return self.fn(self.coordinator)
        except (TypeError, ZeroDivisionError, KeyError, IndexError):
            return None

    @property
    def extra_state_attributes(self):
        return self.attrs_fn(self.coordinator) if self.attrs_fn else None


class UebergangSensor(CalcSensor):
    """Status der Übergangszeit; der Verlauf (bis 100 Einträge) wird nicht bei jeder Zustandsänderung aufgezeichnet."""

    _unrecorded_attributes = frozenset({"verlauf"})


class BereichSensor(CalcSensor):
    """Zeit im Richtbereich: Zustand = Überhitzung heute in %, alle Kennwerte und der Verlauf nur als Attribute."""
    _unrecorded_attributes = frozenset({"heute", "verlauf", "zuletzt"})


class WarmwasserSensor(CalcSensor):
    """Warmwasser: Zustand als Text (z. B. „47,0 °C · lädt“), alles Weitere für die Karte (nicht im Verlauf)."""
    _unrecorded_attributes = frozenset({"fenster", "legionellen", "warnungen", "letzte_ladung", "letzte_legionellen", "vorlauf",
                                        "ruecklauf", "pumpe", "kompressor", "ventil_ww", "e1_an", "betriebsart", "frei_ab"})


class ZeitprogrammSensor(CalcSensor):
    """Zeitprogramm: Zustand „aktiv“/„aus“, Einträge, nächste Schaltung und Protokoll für die Karte (nicht im Verlauf)."""
    _unrecorded_attributes = frozenset({"eintraege", "log", "aktionen", "naechste_ts", "betriebsart", "ein", "warmwasser_moeglich", "ww", "warnungen", "wartet", "frost"})


class FuellVerlaufSensor(CalcSensor):
    """Momentaufnahmen für die Füllmengen-Grafik – groß, darum nicht im Verlauf (nur die Anzahl)."""
    _unrecorded_attributes = frozenset({"grenzen", "punkte", "eev_mitte"})


class FuellSensor(CalcSensor):
    """Füllmengen-Vermutung: Kennwerte ändern sich minütlich – nur der Zustand kommt in den Verlauf."""
    _unrecorded_attributes = frozenset({"proben", "seit", "letzte_probe", "unterkuehlung_k", "ueberhitzung_abweichung_k",
                                        "heissgas_ueberhitzung_k", "eev_schritte", "kondensation_ueber_vorlauf_k",
                                        "spreizung_k", "anzeichen_zu_viel", "anzeichen_zu_wenig", "kriterien",
                                        "eev_am_minimum_prozent", "eev_ganz_offen_prozent", "eev_spanne", "p64_mindestoeffnung",
                                        "p32_regelart", "kriterien_je_richtung", "zustaende",
                                        "proben_noetig", "hinweis", "verlauf", "zeichen_an_th", "eev_proben_ohne_vor_abtau", "eev_pendel",
                                        "einschaetzung_wert", "bewertung_nach_zeichen"})


def _t(c, reg):
    v = c.s(reg)
    return None if v is None or v == -32768 else v / 10


def _diff(a, b):
    return None if a is None or b is None else round(a - b, 1)


def _kk(a, b):
    def fn(c):
        return _diff(_t(c, a), _t(c, b)) if c.compressor_running else None
    return fn


class SavingsSensor(AvarmaEntity, SensorEntity):
    """Heizkosten der WP im laufenden Jahr; Monats-/Jahrestabellen als Attribute (nicht aufgezeichnet)."""

    _attr_native_unit_of_measurement = "€"
    _attr_suggested_display_precision = 0
    _attr_icon = "mdi:piggy-bank-outline"
    _unrecorded_attributes = frozenset({"monate", "jahre", "preise", "tage"})

    def __init__(self, c, key, name, what) -> None:
        super().__init__(c, key, name)
        self.what = what
        self.pin(f"sensor.wp_{key}")

    @property
    def native_value(self):
        y = self.coordinator.savings()["jahre"].get(str(dt_util.now().year))
        if not y:
            return None
        if self.what == "wp_ohne_pv":
            return y["kosten"].get("wp_ohne_pv")
        return y["kosten"]["wp"] if self.what == "wp" else y["ersparnis"].get(self.what)

    @property
    def extra_state_attributes(self):
        if self.what != "wp":
            return None
        t = self.coordinator.savings()
        return {**t, "preise": self.coordinator.prices, "tage": self.coordinator.source_days()}


# Neue Sensoren bekommen feste Entity-IDs (wp_…), auch wenn das Gerät umbenannt wurde
FIXED_IDS = {"cop_aktuell": "sensor.wp_cop_aktuell", "heissgas_ueberhitzung": "sensor.wp_heissgas_uberhitzung"}
WP_VGL_IDS = {"strom_heute_wp": "sensor.wp_strom_heute_wp", "leistung_el_wp": "sensor.wp_leistung_elektrisch_wp",
              "waerme_heute_wp": "sensor.wp_warme_heute_wp", "waermeleistung_wp": "sensor.wp_thermische_leistung_wp"}


def _thermal_kw(c):
    return c.thermal_kw()


def _cop_now(c):
    p = c.electric_power()
    if not c.compressor_running or not p or p < 200:
        return None
    return round(_thermal_kw(c) * 1000 / p, 2)


def _cop_attrs(p, w_fn, s_fn):
    """COP/JAZ mit Option „Abtauen gegenrechnen“: Brutto-Wert (wie WP/Zähler) und Wärmeentzug als Attribute."""
    def fn(c):
        w, st, ab = w_fn(c), s_fn(c), c.abtau_kwh(p)
        return {"ohne_abtau_abzug": _ratio(w, st), "waerme_brutto_kwh": w, "abtau_waerme_kwh": ab,
                "waerme_netto_kwh": c.waerme_netto(w, p),
                "abtau_anteil_prozent": round(100 * ab / w, 1) if w and ab is not None else None,
                "abtau_erfasst_seit": (c.acc.get("abw") or {}).get("seit")}
    return fn


def _sh_soll(c) -> tuple[float | None, int | None]:
    return c.ueberhitzung_soll()


def _power_attrs(c):
    va = c.apparent_power()
    pf, abgleich = c.leistung_abgleich()
    cfg = c.ext_cfg("strom")
    q = cfg["p"] if cfg and cfg["p"] else None
    q = (" + ".join(q) if isinstance(q, list) else q) or ("WP (U × I)" if c.phasen == 1 else "WP (U × I × Phasenfaktor)")
    wc = c.ext_cfg("waerme")
    wa = c.waerme_abgleich
    wq = (("Wärmemengenzähler" if wc["p"] else f"Durchfluss × Spreizung (WP) × {wa:.3f} (Abgleich mit Wärmemengenzähler)".replace(".", ",")
           if wa else "Durchfluss × Spreizung (WP), Abgleich mit Wärmemengenzähler läuft noch") if wc else "Durchfluss × Spreizung (WP)")
    r = c.zaehler_verhaeltnis
    return {"quelle": q, "quelle_waerme": wq, "scheinleistung_va": None if va is None else round(va), "faktor": None if pf is None else round(pf, 3), "abgleich_mit": abgleich,
            "spannung_v": None if c.spannung is None else round(c.spannung, 1), "spannung_quelle": c.spannung_quelle,
            "spannung_wp_v": c.u(4381), "spannung_kwh_faktor": round(c.spannung_tag_faktor, 3),
            "abgleich_kwh": round(c.acc.get("pf_m", 0.0), 1), "phasen": c.phasen,
            "phasenfaktor": round(c.phasen_faktor, 3), "wp_stromzaehler_faktor": round(c.strom_faktor, 3),
            "zaehler_verhaeltnis": None if r is None else round(r, 3),
            **{f"jetzt_{k}_w": v for k, v in (c.power_sources() or {}).items()},
            "aufteilung": ("anteilig wie das ganze Haus" if c.pv_sensor else "Netz zuerst") if c.grid_sensor else None}


def _ratio(w, s):
    return round(w / s, 2) if w is not None and s else 0


def _clock(c):
    d, t = c.u(4106), c.u(4107)
    if d is None or t is None:
        return None
    return f"{d % 256:02d}.{d // 256:02d}. {t // 256:02d}:{t % 256:02d}"


async def async_setup_entry(hass: HomeAssistant, entry: ConfigEntry, add: AddEntitiesCallback) -> None:
    c: AvarmaCoordinator = hass.data[DOMAIN][entry.entry_id]
    ents: list[SensorEntity] = []
    for reg, key, name, signed, sc, unit, prec, dclass, diag in LIVE:
        sclass = None
        if unit and dclass != H and key not in NOT_MEASUREMENT:
            sclass = SensorStateClass.MEASUREMENT
        if key in ("betriebsstd", "starts_wp", "abtau_anz"):
            sclass = SensorStateClass.TOTAL_INCREASING
        ents.append(RegisterSensor(c, key, name, reg, signed, sc, unit, prec, dclass, diag, sclass))
    for p, sc, unit, mn, mx, lvl, grp, name, desc in P:
        if p in LIVE_P:
            continue
        prec = 2 if sc == 0.01 else (1 if sc == 0.1 else 0)
        ent = RegisterSensor(c, f"p{p:03d}", f"P{p:02d} {name}", addr(p), True, sc, unit, prec, None, True)
        ent.pin(f"sensor.{slugify(f'WP P{p:02d} {id_name(p, name)}')}")  # Entity-ID bleibt beim früheren Namen
        ents.append(ent)

    E, TI, MS = SensorDeviceClass.ENERGY, SensorStateClass.TOTAL_INCREASING, SensorStateClass.MEASUREMENT
    xs, xw = c.ext("strom"), c.ext("waerme")  # eigene Zähler: Namen ohne „Display“/„WP-Zähler“
    calc = [
        ("spreizung", "Spreizung VL-RL", lambda c: _diff(_t(c, 4366), _t(c, 4365)), "K", None, MS, None),
        ("waermeleistung", "Thermische Leistung", _thermal_kw, "kW", SensorDeviceClass.POWER, MS, None),
        ("modus_text", "Modus", lambda c: MODES_SHORT.get(c.u(4097), c.u(4097)), None, None, None, None),
        ("avg_laufzeit", "Ø Laufzeit pro Start heute",
         lambda c: round(c.runtime_today_h() * 60 / c.starts("heute")) if c.starts("heute") else 0,
         "min", None, None, "mdi:timer-outline"),
        ("waerme_heute", "Wärme heute", lambda c: c.energy_today("waerme"), "kWh", E, TI, None),
        ("strom_heute", "Strom heute", lambda c: c.energy_today("strom"), "kWh", E, TI, None),
        ("waerme_monat_disp", "Wärme Monat" if xw else "Wärme Monat (Display)", lambda c: c.energy_month_display("waerme"), "kWh", E, None, None),
        ("strom_monat_disp", "Strom Monat" if xs else "Strom Monat (Display)", lambda c: c.energy_month_display("strom"), "kWh", E, None, None),
        ("cop_heute", "COP heute", lambda c: _ratio(c.waerme_netto(c.energy_today("waerme"), "day"), c.energy_today("strom")),
         None, None, None, "mdi:approximately-equal"),
        ("betrieb_text", "Betrieb aktuell", lambda c: BETRIEB.get(c.u(4612), "unbekannt"), None, None, None, None),
        ("uhr", "Uhr", _clock, None, None, None, "mdi:clock-outline"),
        ("erneuerbar_heute", "Erneuerbar heute", lambda c: c.energy_today("ren"), "kWh", E, None, None),
        ("waerme_jahr_wp", "Wärme Jahr" if xw else "Wärme Jahr (WP-Zähler)", lambda c: c.energy_year("waerme"), "kWh", E, None, None),
        ("strom_jahr_wp", "Strom Jahr" if xs else "Strom Jahr (WP-Zähler)", lambda c: c.energy_year("strom"), "kWh", E, None, None),
        ("ren_monat_disp", "Erneuerbar Monat (Display)", lambda c: c.energy_month_display("ren"), "kWh", E, None, None),
        ("ren_jahr_wp", "Erneuerbar Jahr (WP-Zähler)", lambda c: c.energy_year("ren"), "kWh", E, None, None),
        ("cop_woche", "COP Woche", lambda c: _ratio(c.waerme_netto(c.acc.get("e_waerme_week"), "week"), c.acc.get("e_strom_week")),
         None, None, None, "mdi:approximately-equal"),
        ("cop_monat", "COP Monat", lambda c: _ratio(c.waerme_netto(c.energy_month_display("waerme"), "month"), c.energy_month_display("strom")),
         None, None, None, "mdi:approximately-equal"),
        ("jaz", "JAZ Jahr", lambda c: _ratio(c.waerme_netto(c.energy_year("waerme"), "year"), c.energy_year("strom")),
         None, None, None, "mdi:approximately-equal"),
        ("cop_aktuell", "COP aktuell", _cop_now, None, None, MS, "mdi:approximately-equal"),
        ("ueberhitzung", "Überhitzung", _kk(4361, 4385), "K", None, MS, "mdi:thermometer-chevron-up"),
        ("unterkuehlung", "Unterkühlung", _kk(4386, 4364), "K", None, MS, "mdi:thermometer-chevron-down"),
        ("temphub", "Temperaturhub", _kk(4386, 4385), "K", None, MS, "mdi:arrow-expand-vertical"),
        ("heissgas_ueberhitzung", "Heißgas-Überhitzung", _kk(4359, 4386), "K", None, MS, "mdi:thermometer-chevron-up"),
        ("laufzeit_heute", "Kompressor Laufzeit heute", lambda c: c.runtime_today_h(), "h", H, MS, "mdi:timer"),
        ("starts_24h", "Kompressor Starts 24 h", lambda c: c.starts_24h(), "Starts", None, MS, "mdi:counter"),
    ]
    cop_p = {"cop_heute": ("day", lambda c: c.energy_today("waerme"), lambda c: c.energy_today("strom")),
             "cop_woche": ("week", lambda c: c.acc.get("e_waerme_week"), lambda c: c.acc.get("e_strom_week")),
             "cop_monat": ("month", lambda c: c.energy_month_display("waerme"), lambda c: c.energy_month_display("strom")),
             "jaz": ("year", lambda c: c.energy_year("waerme"), lambda c: c.energy_year("strom"))}
    for key, name, fn, unit, dclass, sclass, icon in calc:
        ent = CalcSensor(c, key, name, fn, unit, dclass, sclass, icon)
        if key in cop_p and c.abtau_abziehen:
            ent.attrs_fn = _cop_attrs(*cop_p[key])
        if key in FIXED_IDS:
            ent.pin(FIXED_IDS[key])
        ents.append(ent)
    if c.abtau_abziehen:  # nur mit Option „Wärmeentzug beim Abtauen gegenrechnen“
        for p, key, name, sc in (("day", "abtau_waerme_heute", "Abtau-Wärmeentzug heute", TI),
                                 ("week", "abtau_waerme_woche", "Abtau-Wärmeentzug Woche", None),
                                 ("month", "abtau_waerme_monat", "Abtau-Wärmeentzug Monat", None),
                                 ("year", "abtau_waerme_jahr", "Abtau-Wärmeentzug Jahr", None)):
            ent = CalcSensor(c, key, name, (lambda p: lambda c: c.abtau_kwh(p))(p), "kWh", E, sc, "mdi:snowflake-melt",
                             attrs=(lambda p: lambda c: {"erfasst_seit": (c.acc.get("abw") or {}).get("seit")})(p), prec=2)
            ent.pin(f"sensor.wp_{key.replace('ae', 'a')}")
            ents.append(ent)
    ent = CalcSensor(c, "vorlauf_soll_wirksam", "Vorlauf-Soll wirksam", lambda c: (c.vorlauf_bereich() or {}).get("soll"), "°C",
                     T, MS, "mdi:thermometer-check", attrs=lambda c: {k: v for k, v in (c.vorlauf_bereich() or {}).items() if k != "soll"},
                     prec=1)
    ent.pin("sensor.wp_vorlauf_soll_wirksam")
    ents.append(ent)
    xs = c.ext_cfg("strom")
    if xs and isinstance(xs["i"], list) and len(xs["i"]) > 1:  # Stromstärke mehrerer Phasen: Mittelwert
        ids = xs["i"]
        ent = CalcSensor(c, "strom_eigen", "Strom (eigener Zähler)", lambda c: c.mittelwert(ids, -1), "A",
                         SensorDeviceClass.CURRENT, MS, "mdi:current-ac",
                         attrs=lambda c: {"phasen": {e: c.mittelwert(e, -1) for e in ids}, "berechnung": "Mittelwert der Phasen"})
        ent.pin("sensor.wp_strom_eigener_zahler")
        ents.append(ent)
    hz_attrs = lambda p: lambda c: {  # noqa: E731
        "e1_laufzeit_min": c.heizstab_wert(p, 2), "e2_laufzeit_min": c.heizstab_wert(p, 3),
        "e1_einschaltungen_beim_abtauen": c.heizstab_wert(p, 4), "p116_einrechnen": c.u(addr(116)),
        "e1_leistung_kw_p118": c.heizstab_kw(1), "e2_leistung_kw_p119": c.heizstab_kw(2),
        "erfasst_seit": (c.acc.get("hz") or {}).get("seit")}
    for p, key, name, sc in (("day", "heizstab_strom_heute", "Heizstab Strom heute", TI),
                             ("month", "heizstab_strom_monat", "Heizstab Strom Monat", None),
                             ("year", "heizstab_strom_jahr", "Heizstab Strom Jahr", None)):
        ent = CalcSensor(c, key, name, (lambda p: lambda c: c.heizstab_wert(p, 1))(p), "kWh", E, sc, "mdi:heating-coil",
                         attrs=hz_attrs(p), prec=2)
        ent.pin(f"sensor.wp_{key}")
        ents.append(ent)
    ent = CalcSensor(c, "heizstab_e1_laufzeit_heute", "Heizstab E1 Laufzeit heute", lambda c: c.heizstab_wert("day", 2),
                     "min", None, TI, "mdi:timer-outline", prec=1)
    ent.pin("sensor.wp_heizstab_e1_laufzeit_heute")
    ents.append(ent)
    ent = CalcSensor(c, "ueberhitzung_soll", "Überhitzung Soll", lambda c: _sh_soll(c)[0], "K", None, MS,
                     "mdi:thermometer-check", attrs=lambda c: {"parameter": f"P{_sh_soll(c)[1]}" if _sh_soll(c)[1] else None})
    ent.pin("sensor.wp_uberhitzung_soll")
    ents.append(ent)
    ent = BereichSensor(c, "kk_richtbereich", "Überhitzung im Richtbereich heute",
                        lambda c: (c.kk_bereich()["heute"].get("ueberhitzung") or {}).get("im_prozent"), "%", None, MS,
                        "mdi:chart-timeline-variant", attrs=lambda c: c.kk_bereich(), prec=0)
    ent.pin("sensor.wp_uberhitzung_im_richtbereich_heute")
    ents.append(ent)
    ent = FuellSensor(c, "kaeltemittel_fuellung", "Kältemittel-Füllmenge (Vermutung)", lambda c: c.fuellung()[0], None, None, None,
                     "mdi:gauge", attrs=lambda c: c.fuellung()[1])
    ent.pin("sensor.wp_kaltemittel_fullmenge_vermutung")
    ents.append(ent)
    def _ww_heute(feld):  # Tageszähler (Langzeitstatistik: Summe je Stunde/Tag bleibt dauerhaft erhalten)
        def f(c):
            w = c.acc.get("ww") or {}
            if c.u(addr(63)) != 1 or w.get("tag") != period_key("day", dt_util.now()):
                return 0 if c.u(addr(63)) == 1 else None
            return round(w.get(feld, 0), 1)
        return f
    ents.append(CalcSensor(c, "ww_ladungen_heute", "Warmwasser-Ladungen heute", _ww_heute("ladungen"), None, None,
                           SensorStateClass.TOTAL_INCREASING, "mdi:water-boiler"))
    ents.append(CalcSensor(c, "ww_ladezeit_heute", "Warmwasser-Ladezeit heute", _ww_heute("minuten"), "min", None,
                           SensorStateClass.TOTAL_INCREASING, "mdi:timer-outline", prec=0))
    ent = WarmwasserSensor(c, "warmwasser", "Warmwasser", lambda c: c.ww_info()[0], None, None, None, "mdi:water-boiler",
                           attrs=lambda c: c.ww_info()[1])
    ent.pin("sensor.wp_warmwasser")
    ents.append(ent)
    ent = ZeitprogrammSensor(c, "zeitprogramm", "Zeitprogramm", lambda c: "aktiv" if c.zp.get("aktiv") else "aus",
                             None, None, None, "mdi:calendar-clock", attrs=lambda c: c.zp_info())
    ent.pin("sensor.wp_zeitprogramm")
    ents.append(ent)
    ent = FuellVerlaufSensor(c, "kaeltemittel_verlauf", "Kältemittel-Füllmenge Momentaufnahmen",
                             lambda c: len(c.fuell_verlauf()["punkte"]), None, None, None, "mdi:chart-bell-curve",
                             attrs=lambda c: c.fuell_verlauf())
    ent.pin("sensor.wp_kaltemittel_fullmenge_momentaufnahmen")
    ents.append(ent)
    ent = CalcSensor(c, "leistung_el", "Leistung elektrisch", lambda c: c.electric_power(), "W",
                     SensorDeviceClass.POWER, MS, "mdi:flash", attrs=_power_attrs)
    ent.pin("sensor.wp_leistung_elektrisch")  # einheitlich wp_…, auch bei umbenanntem Gerät
    ents.append(ent)
    # Mit eigenem Zähler: die Werte der WP zum Vergleich (Graphen im Dashboard, Option „WP-Werte zusätzlich zeigen“)
    wp_vgl = []
    if xs:
        wp_vgl += [("strom_heute_wp", "Strom heute (WP)", lambda c: c.energy_today("strom", True), "kWh", E, TI, "mdi:flash"),
                   ("leistung_el_wp", "Leistung elektrisch (WP)", lambda c: c.electric_power(True), "W",
                    SensorDeviceClass.POWER, MS, "mdi:flash")]
    if xw:
        wp_vgl += [("waerme_heute_wp", "Wärme heute (WP)", lambda c: c.energy_today("waerme", True), "kWh", E, TI, "mdi:fire"),
                   ("waermeleistung_wp", "Thermische Leistung (WP)", lambda c: c.thermal_kw(True), "kW",
                    SensorDeviceClass.POWER, MS, "mdi:fire")]
    for key, name, fn, unit, dclass, sclass, icon in wp_vgl:
        ent = CalcSensor(c, key, name, fn, unit, dclass, sclass, icon)
        ent.pin(WP_VGL_IDS[key])
        ents.append(ent)
    ents.append(SavingsSensor(c, "heizkosten_wp_jahr", "Heizkosten WP Jahr", "wp"))
    for f, label in (("oel", "Heizöl"), ("gas", "Gas"), ("pellets", "Pellets"), ("holz", "Stückholz")):
        ents.append(SavingsSensor(c, f"ersparnis_jahr_{f}", f"Ersparnis zu {label}", f))
    if c.grid_sensor:
        ents.append(SavingsSensor(c, "heizkosten_wp_ohne_pv_jahr", "Heizkosten WP ohne PV Jahr", "wp_ohne_pv"))
        ents.append(SavingsSensor(c, "ersparnis_jahr_pv", "Ersparnis durch PV", "pv"))
    for key, name, unit, dclass, fn, icon in (
            ("regelung_verschiebung", "Regelung Heizkurven-Verschiebung", "K", None, lambda c: c.rg_info.get("ziel"), "mdi:tune-variant"),
            ("raumtemperatur_mittel", "Raumtemperatur Mittel", "°C", T, lambda c: c.room_now, "mdi:home-thermometer"),
            ("aussentemperatur_regelung", "Außentemperatur eigener Fühler", "°C", T, lambda c: c.outdoor_ext, "mdi:thermometer"),
            ("prognose_minimum_24h", "Prognose Minimum 24 h", "°C", T, lambda c: c.rg_info.get("prognose_min"), "mdi:weather-snowy")):
        attrs = {"regelung_verschiebung": lambda c: c.rg_info,
                 "raumtemperatur_mittel": lambda c: {  # für den Verlaufsgraphen mit den gewählten Fühlern
                     "fuehler": list(c.entry.options.get(CONF_ROOM_SENSORS) or []),
                     "aussen_fuehler": [e for e in [c.entry.options.get(CONF_OUTDOOR_SENSOR)] if e]}}.get(key)
        ent = CalcSensor(c, key, name, fn, unit, dclass, MS, icon, attrs=attrs, prec=1)
        ent.pin(f"sensor.wp_{key}")
        ents.append(ent)
    ent = UebergangSensor(c, "ubergangszeit_status", "Übergangszeit Status", lambda c: c.uz_info.get("status"),
                     icon="mdi:weather-partly-cloudy", attrs=lambda c: c.uz_info)
    ent.pin("sensor.wp_ubergangszeit_status")
    ents.append(ent)
    for key, name, unit, fn, icon in (
            ("heizlast", "Heizlast bei Norm-Außentemperatur", "kW", lambda h: h["heizlast_kw"], "mdi:home-thermometer"),
            ("heizwaermebedarf_jahr", "Heizwärmebedarf Jahr (WP)", "kWh", lambda h: h["jahr_kwh"], "mdi:home-lightning-bolt")):
        ent = CalcSensor(c, key, name, (lambda fn: lambda c: fn(c.heat_demand()))(fn), unit, None, None, icon,
                         attrs=(lambda c: c.heat_demand()) if key == "heizwaermebedarf_jahr" else None)
        ent.pin(f"sensor.wp_{key}")
        ents.append(ent)
    for key, name, fn, sclass in (("abtauungen_heute", "Abtauungen heute", lambda c: c.abtau_heute(), TI),
                                  ("abtauungen_24_h", "Abtauungen 24 h", lambda c: c.abtau_24h(), MS)):
        ent = CalcSensor(c, key, name, fn, "Abtauungen", None, sclass, "mdi:snowflake-melt")
        ent.pin(f"sensor.wp_{key}")
        ents.append(ent)
    ent = CalcSensor(c, "schreibvorgange_heute", "Schreibvorgänge heute", lambda c: c._schreib_tag()["heute"],
                     "Schreibvorgänge", None, TI, "mdi:database-edit", attrs=lambda c: c.schreib_info())
    ent.pin("sensor.wp_schreibvorgange_heute")
    ents.append(ent)
    ent = CalcSensor(c, "schreibvorgange_gesamt", "Schreibvorgänge gesamt", lambda c: c._schreib_tag()["gesamt"],
                     "Schreibvorgänge", None, TI, "mdi:database-edit-outline", attrs=lambda c: {"seit": c._schreib_tag().get("seit")})
    ent.pin("sensor.wp_schreibvorgange_gesamt")
    ents.append(ent)
    for name, label in (("heute", "heute"), ("woche", "Woche"), ("monat", "Monat"), ("jahr", "Jahr")):
        ents.append(CalcSensor(c, f"um_starts_{name}", f"Kompressor-Starts {label}",
                               (lambda n: lambda c: c.starts(n))(name), "Starts", None, TI, "mdi:counter"))
    for kind, label in (("waerme", "Wärme"), ("strom", "Strom"), ("ren", "Erneuerbar")):
        for p, plabel in (("week", "Woche"), ("month", "Monat"), ("year", "Jahr")):
            if kind == "ren" and p != "week":
                continue  # Monat/Jahr kommen direkt aus den WP-Zählern
            k = f"{kind}_{p}"
            ents.append(CalcSensor(c, f"um_{k}", f"{label} {plabel}",
                                   (lambda k: lambda c: c.acc.get(f"e_{k}"))(k), "kWh", E, TI, None, prec=1))
    if c.grid_sensor:
        for p, label in (("day", "heute"), ("week", "Woche"), ("month", "Monat"), ("year", "Jahr")):
            ent = CalcSensor(
                c, f"netzanteil_{p}", f"Netzanteil Strom {label}",
                (lambda p: lambda c: None if c.grid_share(p) is None else round(c.grid_share(p) * 100, 1))(p),
                "%", None, MS, "mdi:transmission-tower", prec=0,
                attrs=(lambda p: lambda c: {"gemessen_kwh": c.acc.get(f"g_{p}_m"), "netz_kwh": c.acc.get(f"g_{p}_g"),
                                            "netzsensor": c.grid_sensor})(p))
            ent.pin(f"sensor.wp_netzanteil_strom_{label.lower()}")  # einheitlich wp_…, auch bei umbenanntem Gerät
            ents.append(ent)
            srcs = [("netz", "Netz", "mdi:transmission-tower"), ("pv", "PV", "mdi:solar-power")]
            if c.battery_sensor:
                srcs.insert(1, ("akku", "Akku", "mdi:home-battery"))
            else:
                srcs[1] = ("pv", "PV/Akku", "mdi:solar-power")
            for src, slabel, icon in srcs:
                ent = CalcSensor(c, f"strom_{src}_{p}", f"Strom aus {slabel} {label}",
                                 (lambda p, src: lambda c: c.source_kwh(p, src))(p, src), "kWh", E, TI, icon, prec=2)
                ent.pin(f"sensor.wp_strom_aus_{src}_{label.lower()}")
                ents.append(ent)
    for key, name, start in (("e_prod_h", "Energie erzeugt Stunden (roh)", 5120),
                             ("e_verb_h", "Energie verbraucht Stunden (roh)", 5254)):
        s = CalcSensor(c, key, name, (lambda a: lambda c: None if c.u(a) is None
                                      else ",".join(str(c.s(a + i)) for i in range(24)))(start))
        s._attr_entity_category = EntityCategory.DIAGNOSTIC
        ents.append(s)
    ents.append(CalcSensor(
        c, "fehler_text", "Aktive Fehler",
        lambda c: None if c.fault_list() is None else (", ".join(f[:3] for f in c.fault_list()) or "keine"),
        icon="mdi:alert-circle-outline", attrs=lambda c: {"details": c.fault_list() or [], "hinweise": c.fault_hints(c.fault_list() or [])}))
    ents.append(CalcSensor(
        c, "fehlerspeicher", "Fehlerspeicher", lambda c: len(c.fault_history()),
        icon="mdi:history", attrs=lambda c: {"liste": c.fault_history(), "hinweise": c.fault_hints(c.fault_history())}))

    for key, name, fn, unit, sclass, icon, pin_id in (
        (
            "eev_regler_status",
            "EEV-Regler Status",
            lambda c: c.eev_regler.status,
            None,
            None,
            "mdi:information-outline",
            "sensor.wp_eev_regler_status",
        ),
        (
            "eev_soll_ist_abweichung",
            "EEV Soll-Ist Abweichung",
            lambda c: abs(c.u(4376) - c.u(6663))
            if c.u(4376) is not None and c.u(6663) is not None
            else None,
            "P",
            MS,
            "mdi:delta",
            "sensor.wp_eev_soll_ist_abweichung",
        ),
        (
            "eev_ziel_ueberhitzung_aktuell",
            "EEV Ziel-Überhitzung aktuell",
            lambda c: c.eev_regler._ziel_sh(
                float(c.u(4373)),
                float(get_eev_state(c).get("ziel_ueberhitzung", 2.0)),
                float(get_eev_state(c).get("sh_hz_spreizung", 0.0)),
            )
            if c.u(4373) is not None
            else None,
            "K",
            MS,
            "mdi:target-variant",
            "sensor.wp_eev_ziel_ueberhitzung_aktuell",
        ),

        (
            "eev_korrektur",
            "EEV Korrektur (Regler)",
            lambda c: get_eev_state(c).get("korr"),
            "P",
            MS,
            "mdi:tune",
            "sensor.wp_eev_korrektur",
        ),
    ):
        ent = CalcSensor(c, key, name, fn, unit, None, sclass, icon, prec=1 if unit == "K" else (0 if unit else None))
        ent.pin(pin_id)
        ents.append(ent)
    add(ents)
