"""Resolve local board registration and historical electrical values by serial."""

from copy import deepcopy
import math
import re


def _serial(value):
    if not isinstance(value, str) or not re.fullmatch("[0-9A-Fa-f]{12}", value):
        raise ValueError("板卡序列号必须为 12 位十六进制")
    return value.upper()


def historical_profile(settings, serial):
    serial = _serial(serial)
    profiles = settings.get("rl_reference_by_serial", {})
    record = profiles.get(serial) if isinstance(profiles, dict) else None
    if not isinstance(record, dict):
        return None
    try:
        source = _serial(record["source_serial"])
        resistance = float(record["resistance_ohm"])
        inductance = float(record["inductance_mh"])
        if not all(math.isfinite(value) and value > 0 for value in (resistance, inductance)):
            return None
    except (KeyError, TypeError, ValueError, OverflowError):
        return None
    return dict(resistance_ohm=resistance, inductance_mh=inductance, source_serial=source,
                status=str(record.get("status") or "历史记录，待核对"))


def registered_slot(settings, serial):
    serial = _serial(serial)
    matches = [row["slot"] for row in settings.get("boards", ()) if row.get("serial", "").upper() == serial]
    if len(matches) > 1:
        raise ValueError(f"{serial} 在本机登记了多个杆号，请先修正登记")
    return matches[0] if matches else None


def check_slot(settings, serial, slot):
    serial = _serial(serial)
    if type(slot) is not int or not 1 <= slot <= 6:
        raise ValueError("网口通道应为 1–6 的整数")
    rows = settings.get("boards", ())
    if [row.get("slot") for row in rows] != list(range(1, 7)):
        raise ValueError("板卡登记应包含通道 1–6，请先修正登记")
    registered = registered_slot(settings, serial)
    occupant = rows[slot - 1].get("serial", "").upper()
    if registered is not None and registered != slot:
        raise ValueError(f"{serial} 已登记在杆 {registered}，请先核对物理杆号并修正登记")
    if occupant and occupant != serial:
        raise ValueError(f"杆 {slot} 已登记 {occupant}，请先修正登记")


def bind_slot(settings, serial, slot):
    check_slot(settings, serial, slot)
    updated = deepcopy(settings)
    row = updated["boards"][slot - 1]
    if not row.get("serial"):
        for key in ("extend_sign", "current_a", "ramp_s"):
            row.pop(key, None)
    row["serial"] = _serial(serial)
    return updated
