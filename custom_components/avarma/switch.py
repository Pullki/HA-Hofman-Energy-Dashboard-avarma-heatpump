"""Ein/Aus, Nachtmodus und Code-Freigaben."""

from __future__ import annotations

from homeassistant.components import logbook
from homeassistant.components.switch import SwitchEntity
from homeassistant.config_entries import ConfigEntry
from homeassistant.core import HomeAssistant
from homeassistant.exceptions import HomeAssistantError
from homeassistant.helpers.entity_platform import AddEntitiesCallback
from .eev_regler import REG_EEV_HAND, get_eev_state

from .const import DOMAIN, REG_ON
from .entity import AvarmaEntity
from .params import addr


class RegSwitch(AvarmaEntity, SwitchEntity):
    def __init__(self, c, key, name, reg, icon=None) -> None:
        super().__init__(c, key, name)
        self.reg = reg
        if icon:
            self._attr_icon = icon

    @property
    def is_on(self):
        v = self.coordinator.u(self.reg)
        return None if v is None else v == 1

    async def _set(self, v: int) -> None:
        await self.coordinator.async_write(self.reg, v)
        logbook.async_log_entry(self.hass, "Wärmepumpe", f"{self.name} {'ein' if v else 'aus'}geschaltet", DOMAIN, self.entity_id)

    async def async_turn_on(self, **kwargs) -> None:
        await self._set(1)

    async def async_turn_off(self, **kwargs) -> None:
        await self._set(0)

class EEVHandbetriebSwitch(AvarmaEntity, SwitchEntity):
    """Manuellen EEV-Handbetrieb aktivieren oder deaktivieren."""

    _attr_icon = "mdi:valve"

    def __init__(self, c) -> None:
        super().__init__(c, "eev_handbetrieb", "EEV A Handbetrieb Freigabe")
        self.pin("switch.wp_eev_a_handbetrieb_freigabe")

    @property
    def is_on(self):
        value = self.coordinator.u(6662)
        return None if value is None else value == 1

    async def async_turn_on(self, **kwargs) -> None:
        position = self.coordinator.u(4376)

        if position is None:
            raise HomeAssistantError(
                "Aktuelle EEV-Position ist nicht verfügbar."
            )

        if not 90 <= position <= 200:
            raise HomeAssistantError(
                f"EEV-Position {position} liegt außerhalb des erlaubten Bereichs (90–200)."
            )

        await self.coordinator.async_write(6663, position)
        await self.coordinator.async_write(6662, 1)

    async def async_turn_off(self, **kwargs) -> None:
        await self.coordinator.async_write(6662, 0)

class EEVReglerSwitch(AvarmaEntity, SwitchEntity):
    """Aktiviert oder deaktiviert den automatischen EEV-Regler."""

    _attr_icon = "mdi:valve"

    def __init__(self, c) -> None:
        super().__init__(c, "eev_regler_aktiv", "EEV-Regler aktiv")
        self.pin("switch.wp_eev_regler_aktiv")

    @property
    def available(self) -> bool:
        return True

    @property
    def is_on(self) -> bool:
        return bool(get_eev_state(self.coordinator).get("on"))

    async def async_turn_on(self, **kwargs) -> None:
        get_eev_state(self.coordinator)["on"] = True
        self.coordinator._store.async_delay_save(lambda: self.coordinator.acc, 5)
        self.async_write_ha_state()

    async def async_turn_off(self, **kwargs) -> None:
        get_eev_state(self.coordinator)["on"] = False
        self.coordinator._store.async_delay_save(lambda: self.coordinator.acc, 5)
        if self.coordinator.u(REG_EEV_HAND) == 1:
            await self.coordinator.async_write(REG_EEV_HAND, 0, wer="EEV-Regler")
        self.coordinator.eev_regler.status = "Maschinen-Automatik: Regler aus"
        self.async_write_ha_state()


class UnlockSwitch(AvarmaEntity, SwitchEntity):
    """Benutzer-Freigabe: per Schalter (15 min). Techniker-Freigabe: nur per Code. Ausschalten sperrt sofort."""

    def __init__(self, c, key, name, tech: bool) -> None:
        super().__init__(c, key, name)
        self.tech = tech
        self._attr_icon = "mdi:account-hard-hat" if tech else "mdi:lock-open-variant"

    @property
    def available(self) -> bool:
        return True

    @property
    def is_on(self) -> bool:
        return self.coordinator.tech_unlocked if self.tech else self.coordinator.user_unlocked

    async def async_turn_on(self, **kwargs) -> None:
        if self.tech:
            self.coordinator.unlock_tech_switch()
        else:
            self.coordinator.unlock_user()

    async def async_turn_off(self, **kwargs) -> None:
        self.coordinator.lock(tech_only=self.tech)


class RegelungSwitch(AvarmaEntity, SwitchEntity):
    """Eigene Regelung: verschiebt die Heizkurve der WP (P09) sanft nach Raumtemperatur, Sonne und Frostprognose."""

    _attr_icon = "mdi:tune-variant"

    @property
    def available(self) -> bool:
        return True

    @property
    def is_on(self) -> bool:
        return bool(self.coordinator.rg.get("on"))

    async def async_turn_on(self, **kwargs) -> None:
        await self.coordinator.async_regelung_set(True)

    async def async_turn_off(self, **kwargs) -> None:
        await self.coordinator.async_regelung_set(False)


class KurveLernenSwitch(AvarmaEntity, SwitchEntity):
    """Steigung der eingebauten Heizkurve (P08) einmal am Tag aus der Raum-Nachführung nachstellen."""

    _attr_icon = "mdi:chart-bell-curve-cumulative"

    @property
    def available(self) -> bool:
        return True

    @property
    def is_on(self) -> bool:
        return bool(self.coordinator.rg.get("kurve_lernen"))

    async def async_turn_on(self, **kwargs) -> None:
        await self.coordinator.async_kurve_lernen_set(True)

    async def async_turn_off(self, **kwargs) -> None:
        await self.coordinator.async_kurve_lernen_set(False)


class TagSwitch(AvarmaEntity, SwitchEntity):
    """Wärmste Stunden nutzen: Kurve laut Prognose in den wärmsten Stunden anheben, in den kältesten absenken."""

    _attr_icon = "mdi:weather-sunset-up"

    @property
    def available(self) -> bool:
        return True

    @property
    def is_on(self) -> bool:
        return bool(self.coordinator.rg.get("tag_on"))

    async def async_turn_on(self, **kwargs) -> None:
        await self.coordinator.async_tag_set(True)

    async def async_turn_off(self, **kwargs) -> None:
        await self.coordinator.async_tag_set(False)


class NachtAusgleichSwitch(AvarmaEntity, SwitchEntity):
    """Nachtabsenkung ausgleichen: Senkt die WP im Nachtmodus ihr Soll um 2 K, P09 so lange um 2 K anheben."""

    _attr_icon = "mdi:weather-night"

    @property
    def available(self) -> bool:
        return True

    @property
    def is_on(self) -> bool:
        return bool(self.coordinator.rg.get("nacht_ausgleich"))

    async def async_turn_on(self, **kwargs) -> None:
        await self.coordinator.async_nacht_ausgleich_set(True)

    async def async_turn_off(self, **kwargs) -> None:
        await self.coordinator.async_nacht_ausgleich_set(False)


class UebergangSwitch(AvarmaEntity, SwitchEntity):
    """Übergangszeit (Technikerzugang, auf eigene Gefahr): bei milder Außentemperatur P60/P45/P114 umstellen."""

    _attr_icon = "mdi:weather-partly-cloudy"

    @property
    def available(self) -> bool:
        return True

    @property
    def is_on(self) -> bool:
        return bool(self.coordinator.uz.get("on"))

    async def async_turn_on(self, **kwargs) -> None:
        await self.coordinator.async_uebergang_set(True)

    async def async_turn_off(self, **kwargs) -> None:
        await self.coordinator.async_uebergang_set(False)


class StufenSwitch(AvarmaEntity, SwitchEntity):
    """Kompressor-Stufen der Übergangszeit: unterhalb der Übergangszeit P45 nach Außentemperatur begrenzen."""

    _attr_icon = "mdi:stairs"

    def __init__(self, c, key, name) -> None:
        super().__init__(c, key, name)
        self.pin("switch.wp_uz_kompressor_stufen")

    @property
    def available(self) -> bool:
        return True

    @property
    def is_on(self) -> bool:
        return bool(self.coordinator.uz.get("stufen_on"))

    async def async_turn_on(self, **kwargs) -> None:
        await self.coordinator.async_uz_stufen_set(True)

    async def async_turn_off(self, **kwargs) -> None:
        await self.coordinator.async_uz_stufen_set(False)


class HinweisSwitch(AvarmaEntity, SwitchEntity):
    """Warnhinweis der Übergangszeit gelesen und bestätigt (blendet den Hinweis im Dashboard aus)."""

    _attr_icon = "mdi:alert-check"

    def __init__(self, c, key, name) -> None:
        super().__init__(c, key, name)
        self.pin("switch.wp_uz_hinweis_bestatigt")

    @property
    def available(self) -> bool:
        return True

    @property
    def is_on(self) -> bool:
        return bool(self.coordinator.uz.get("hinweis_ok"))

    async def _set(self, on: bool) -> None:
        self.coordinator.uz["hinweis_ok"] = on
        self.coordinator._uz_log("Warnhinweis bestätigt" if on else "Warnhinweis wieder eingeblendet")
        self.async_write_ha_state()

    async def async_turn_on(self, **kwargs) -> None:
        await self._set(True)

    async def async_turn_off(self, **kwargs) -> None:
        await self._set(False)


async def async_setup_entry(hass: HomeAssistant, entry: ConfigEntry, add: AddEntitiesCallback) -> None:
    c = hass.data[DOMAIN][entry.entry_id]
    add([
        EEVHandbetriebSwitch(c),
        RegSwitch(c, "switch_ein", "Ein/Aus", REG_ON, "mdi:power"),
        RegSwitch(c, "nachtmodus", "Nachtmodus", addr(17), "mdi:weather-night"),
        UnlockSwitch(c, "benutzer_freigabe", "Benutzer-Freigabe", False),
        UnlockSwitch(c, "techniker_freigabe", "Techniker-Freigabe", True),
        RegelungSwitch(c, "eigene_regelung", "Eigene Regelung"),
        KurveLernenSwitch(c, "heizkurve_lernen", "Heizkurve lernen (P08)"),
        TagSwitch(c, "warmste_stunden", "Wärmste Stunden nutzen"),
        NachtAusgleichSwitch(c, "nachtabsenkung_ausgleichen", "Nachtabsenkung ausgleichen"),
        UebergangSwitch(c, "uebergangszeit", "Übergangszeit"),
        HinweisSwitch(c, "uz_hinweis", "Übergangszeit Hinweis bestätigt"),
        StufenSwitch(c, "uz_kompressor_stufen", "Kompressor-Stufen"),
        EEVReglerSwitch(c),
    ])
