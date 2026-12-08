"""Host decoding of the 0.5.3 first-event and first-fault commissioning blocks.

Frames are built by C field name, parsed from the firmware headers, so a
wrong index or enum order in the Python decoder fails here rather than being
mirrored by hand.
"""
import importlib.util
from pathlib import Path
import re
import struct
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("read_status", ROOT / "scripts" / "read_status.py")
status = importlib.util.module_from_spec(spec)
spec.loader.exec_module(status)

HEADER = (ROOT / "app" / "commission_diagnostics.h").read_text()
STAGE_HEADER = (ROOT / "platform" / "stm32f103" / "commission_stage.h").read_text()
ABSENT = 0xFFFFFFFF


def struct_fields(name: str) -> list[str]:
    body = re.search(r"typedef struct \{([^{}]*)\} " + name + ";", HEADER)[1]
    body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
    fields = []
    for declaration in body.split(";"):
        declaration = declaration.strip()
        if not declaration:
            continue
        kind, names = declaration.split(None, 1)
        if kind == "commission_diagnostics_t":
            fields.extend(struct_fields("commission_diagnostics_t"))
        else:
            assert kind in ("uint32_t", "int32_t"), declaration
            fields.extend(item.strip() for item in names.split(","))
    return fields


def enum_names(source: str, name: str, prefix: str) -> tuple:
    body = re.search(r"enum " + name + r" \{(.*?)\};", source, re.S)[1]
    return tuple(item.strip()[len(prefix):].lower() for item in body.split(",") if item.strip())


EVENT_FIELDS = struct_fields("commission_diagnostics_t")
FAULT_FIELDS = struct_fields("commission_fault_t")


def block(fields: list[str], identity: int, **values) -> bytes:
    words = [0] * len(fields)
    words[fields.index("magic")] = identity
    words[fields.index("seq")] = 2
    words[fields.index("schema")] = 1
    for name, value in values.items():
        words[fields.index(name)] = value & 0xFFFFFFFF
    return struct.pack(f"<{len(words)}I", *words)


def refused_start(**values) -> bytes:
    event = dict(phase=2, reason=4, now_ms=345678, kind=5, state=1, flags=0x15,
                 bench_locked=1, config_valid=1, mode=0, ambient_age_ms=120, plate_age_ms=80,
                 zero_age_ms=ABSENT, ambient_valid=1, plate_valid=1, plate_mc=27350,
                 target_mc=-1500, guard_floor_mc=status.INVALID, baseline_adc=2043,
                 sample_age_ms=ABSENT, pulse_age_ms=ABSENT)
    event.update(values)
    return block(EVENT_FIELDS, 0x54454346, **event)


def pulse_fault(**values) -> bytes:
    record = dict(phase=3, reason=27, now_ms=500200, kind=5, state=4, flags=0x1F, fault_code=3,
                  baseline_adc=2043, low_adc=1552, high_adc=2534, trip_adc=0, adc_flags=2,
                  stage_reason=18, stage_flags=0b10101, sample_age_ms=1, pulse_age_ms=11,
                  last_adc=2045, sample_count=88123, pulses=917,
                  state_after=6, flags_after=0x15, command_source=1, command_seq=4242,
                  command_opcode=8, command_arg=5, command_entry_state=3, command_entry_flags=0x17,
                  command_at_ms=489000, fault_at_ms=500201,
                  adc_index=ABSENT, adc_read_ok=ABSENT, adc_code=ABSENT, adc_vref=ABSENT,
                  adc_supply_mv=ABSENT, adc_valid_count=0, adc_min=ABSENT, adc_max=ABSENT,
                  adc_variance_numerator=ABSENT)
    record.update(values)
    return block(FAULT_FIELDS, 0x54454347, **record)


class CommissionEvidenceTest(unittest.TestCase):
    def test_layout_and_enums_match_the_firmware_headers(self):
        self.assertEqual(len(EVENT_FIELDS) * 4, status.COMMISSION_EVENT_SIZE)
        self.assertEqual(len(FAULT_FIELDS) * 4, status.COMMISSION_FAULT_SIZE)
        self.assertEqual(enum_names(HEADER, "commission_phase", "CD_"), status.COMMISSION_PHASES)
        self.assertEqual(enum_names(HEADER, "commission_origin", "CO_"), status.COMMISSION_ORIGINS)
        self.assertEqual(enum_names(HEADER, "commission_reason", "CD_"), status.COMMISSION_REASONS)
        self.assertEqual(enum_names(STAGE_HEADER, "commission_stage_reason", "CS_"), status.STAGE_REASONS)

    def test_empty_blocks_after_boot_or_prepare_are_valid_and_unrecorded(self):
        for decode, data in ((status.consistent_commission_event, block(EVENT_FIELDS, 0x54454346)),
                             (status.consistent_commission_fault, block(FAULT_FIELDS, 0x54454347))):
            with self.subTest(decode=decode.__name__):
                result = decode(data, data)
                self.assertEqual(result, {"valid": True, "schema": 1, "sequence": 2,
                                          "recorded": False, "phase": "none"})

    def test_refused_start_decodes_reason_inputs_and_sentinels(self):
        data = refused_start()
        result = status.consistent_commission_event(data, data)
        self.assertTrue(result["recorded"])
        self.assertEqual((result["phase"], result["reason"], result["kind"]), ("start", "zero_expired", 5))
        self.assertEqual(result["at_ms"], 345678)
        self.assertEqual(result["fault_code"], 0)
        self.assertEqual(result["plate_c"], 27.35)
        self.assertEqual(result["target_c"], -1.5)
        self.assertIsNone(result["guard_floor_c"])
        self.assertIsNone(result["zero_age_ms"])
        self.assertIsNone(result["sample_age_ms"])
        self.assertEqual(result["mode"], 0)
        self.assertTrue(result["bench_locked"])
        self.assertEqual(result["stage_reason"], "ok")

    def test_prepare_event_has_no_kind(self):
        data = refused_start(phase=1, reason=21, kind=ABSENT, fault_code=2, state=6)
        result = status.consistent_commission_event(data, data)
        self.assertEqual((result["phase"], result["reason"], result["fault_code"]), ("prepare", "zero_range", 2))
        self.assertIsNone(result["kind"])

    def test_pulse_fault_names_the_stage_cause_and_the_originating_command(self):
        data = pulse_fault()
        result = status.consistent_commission_fault(data, data)
        self.assertEqual((result["phase"], result["reason"], result["fault_code"]), ("running", "pulse", 3))
        self.assertEqual(result["stage_reason"], "too_early")
        self.assertEqual((result["sample_age_ms"], result["pulse_age_ms"]), (1, 11))
        self.assertTrue(result["stage_prepared"] and result["stage_pin_low"] and result["stage_selftest_passed"])
        self.assertFalse(result["stage_tripped"] or result["stage_timer_running"])
        self.assertTrue(result["adc_end_of_conversion"])
        self.assertFalse(result["adc_watchdog"])
        self.assertEqual((result["command_source"], result["command_seq"], result["command_opcode"],
                          result["command_arg"]), ("swd", 4242, 8, 5))
        self.assertEqual((result["state_after"], result["fault_at_ms"]), (6, 500201))
        self.assertIsNone(result["zero_adc_code"])
        self.assertIsNone(result["zero_read_ok"])
        self.assertIsNone(result["zero_variance_numerator"])

    def test_zero_fault_reports_the_failing_sample(self):
        data = pulse_fault(phase=1, reason=22, kind=ABSENT, fault_code=2, state=6, stage_reason=0,
                           stage_flags=0, command_opcode=7, command_arg=15000,
                           adc_index=127, adc_read_ok=1, adc_code=2050, adc_vref=1489,
                           adc_supply_mv=3300, adc_valid_count=128, adc_min=1992, adc_max=2104,
                           adc_variance_numerator=128 * 128 * 36)
        result = status.consistent_commission_fault(data, data)
        self.assertEqual((result["reason"], result["zero_sample_index"], result["zero_read_ok"]),
                         ("zero_noise", 127, True))
        self.assertEqual((result["zero_adc_min"], result["zero_adc_max"]), (1992, 2104))
        self.assertEqual(result["zero_variance_numerator"] / 128 ** 2, 36)
        self.assertEqual(result["zero_supply_mv"], 3300)

    def test_external_stop_origin_is_named(self):
        for source, name in enumerate(status.COMMISSION_ORIGINS):
            data = pulse_fault(reason=31, fault_code=8, command_source=source)
            with self.subTest(source=name):
                self.assertEqual(status.consistent_commission_fault(data, data)["command_source"], name)

    def test_rejects_torn_wrong_identity_and_out_of_range_codes(self):
        good = refused_start()
        changed = refused_start(seq=4)
        with self.assertRaisesRegex(ValueError, "changed"):
            status.consistent_commission_event(good, changed)
        with self.assertRaisesRegex(ValueError, "changed"):
            status.consistent_commission_event(good, good[:-4])
        bad_values = (("magic", 0x54454347), ("seq", 3), ("schema", 2), ("phase", 5),
                      ("reason", len(status.COMMISSION_REASONS)), ("stage_reason", len(status.STAGE_REASONS)),
                      ("state", 7), ("fault_code", 10), ("baseline_adc", 4096), ("last_adc", 4096),
                      ("stage_flags", 0x20))
        for field, value in bad_values:
            data = refused_start(**{field: value})
            with self.subTest(field=field), self.assertRaises(ValueError):
                status.consistent_commission_event(data, data)
        # The fault block is not interchangeable with the event block.
        fault = pulse_fault()
        with self.assertRaises(ValueError):
            status.consistent_commission_event(fault[:status.COMMISSION_EVENT_SIZE],
                                               fault[:status.COMMISSION_EVENT_SIZE])
        for field, value in (("fault_code", 0), ("command_source", len(status.COMMISSION_ORIGINS)),
                             ("state_after", 7), ("adc_code", 4096)):
            data = pulse_fault(**{field: value})
            with self.subTest(fault_field=field), self.assertRaises(ValueError):
                status.consistent_commission_fault(data, data)


if __name__ == "__main__":
    unittest.main()
