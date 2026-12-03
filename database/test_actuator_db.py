"""Checks for the actuator database (python -m pytest -q in this folder)."""

from __future__ import annotations

import math
import shutil
from pathlib import Path

import pytest

import actuator_db as adb

DB = adb.load()
SIM = Path(__file__).resolve().parent.parent / "archive" / "sim v6 shallow throw"


def test_loads_and_validates():
    assert adb.validate(DB) == []
    assert len(DB.motors) > 20 and len(DB.servos) >= 5 and len(DB.controllers) > 10


def test_every_part_cites_a_known_source_and_date():
    for p in DB.parts():
        assert p["source_ids"] and all(s in DB.sources for s in p["source_ids"]), p["id"]
        assert p["date_checked"], p["id"]


def test_validate_catches_bad_rows():
    bad = adb.load()
    p = bad.controllers["pololu-drv8874-4035"]
    p["ok_7s_full"] = "no"                                   # 37 V max says yes
    p["source_ids"] = ["S999"]
    p["prov_overrides"] = "guess: price_usd; est: no_such_column"
    errs = "\n".join(adb.validate(bad))
    assert "ok_7s_full" in errs and "S999" in errs and "guess" in errs and "no_such_column" in errs


def test_7s_flag():
    assert adb.ok_7s(34) == "yes" and adb.ok_7s(30) == "marginal" and adb.ok_7s(24) == "no" and adb.ok_7s(None) == "VERIFY"
    assert DB.controllers["dji-c610"]["ok_7s_full"] == "VERIFY"
    assert DB.controllers["basicmicro-roboclaw-2x7a"]["ok_7s_full"] == "yes"
    assert DB.controllers["simplefoc-mini-v1"]["ok_7s_full"] == "no"


def test_provenance_lookup():
    ak = DB.motors["cubemars-ak40-10-v3"]
    assert ak.prov("gear_eff") == "est" and ak.prov("price_usd") == "datasheet"
    assert DB.motors["dji-m2006-p36"].prov("r_ohm") == "reseller"


def test_dc_model_from_five_points():
    m = DB.motors["pololu-25d-12v-9.7-hp-enc"]
    mdl = adb.dc_model(m)
    assert mdl.source == "points"
    assert mdl.r == pytest.approx(12 / 5.0)
    assert mdl.kt == pytest.approx(m["torque_stall_Nm"] / (5.0 - 0.3))
    assert mdl.speed_noload(12.0) / adb.RPM == pytest.approx(1000, rel=1e-6)
    assert mdl.torque_at(0.0, 12.0) == pytest.approx(m["torque_stall_Nm"], rel=1e-6)    # stall is net of drag
    # the brushed 25D still has ~0.1 N m at the chute's 764 rpm on 12 V (design.md 23.1)
    assert 0.09 < mdl.torque_at(764 * adb.RPM, 12.0, 2.1) < 0.13


def test_measured_values_win():
    m = adb.Part(DB.motors["pololu-25d-12v-9.7-hp-enc"])
    m.table = "motors"
    m["meas_speed_noload_rpm"], m["meas_v_V"] = 900.0, 12.0
    assert adb.dc_model(m).speed_noload(12.0) / adb.RPM == pytest.approx(900, rel=1e-6)
    assert adb.dc_model(m, measured=False).speed_noload(12.0) / adb.RPM == pytest.approx(1000, rel=1e-6)


def test_wheel_speed_helpers():
    assert adb.output_speed_ms(adb.wheel_rpm(2.0, 0.096), 0.096) == pytest.approx(2.0)
    assert adb.wheel_rpm(2.0, 0.096) == pytest.approx(398, abs=1)


def test_servo_speed_and_curve():
    s = DB.servos["feetech-sts3250"]
    assert adb.servo_speed(s) == pytest.approx(math.pi / 3 / 0.133)
    assert adb.servo_torque_at(s, adb.servo_speed(s) / 2) == pytest.approx(s["torque_stall_Nm"] / 2)


def test_requirement_checks():
    feed = adb.Requirement("feed", speed_rpm=764, torque_at_speed_Nm=0.06, v_supply_min_V=12.0, feedback_required=True)
    drv = DB.controllers["pololu-drv8874-4035"]
    ok = adb.check(DB.motors["pololu-25d-12v-9.7-hp-enc"], feed, drv)
    assert adb.passes(ok) == "PASS"
    weak = adb.check(DB.motors["pololu-micro-30-hpcb-12v-enc"], feed, drv)
    assert any(c.name == "torque at speed" and c.status == "FAIL" for c in weak)
    drive = adb.Requirement("drive", speed_rpm=376, v_supply_min_V=22.4, v_supply_max_V=29.4, torque_peak_Nm=1.3)
    c37 = adb.check(DB.motors["pololu-37d-24v-19-enc"], drive, drv)
    assert any(c.name == "peak torque" and c.status == "FAIL" for c in c37)
    ak = adb.check(DB.motors["cubemars-ak40-10-v3"], drive)
    assert [c.status for c in ak if c.name == "survives max supply"] == ["UNKNOWN"]     # max voltage not published


def test_costs_and_figures_of_merit():
    m, rc = DB.motors["pololu-37d-24v-19-enc"], DB.controllers["basicmicro-roboclaw-2x7a"]
    assert adb.function_cost(m, rc, share=2) == pytest.approx(60.95 + 79.95 / 2)
    assert adb.function_cost(m, rc, share=2, extra_usd=5) == pytest.approx(60.95 + 79.95 / 2 + 5)
    assert adb.function_cost(DB.motors["generic-jgb37-520-24v"]) is None              # no price yet
    assert adb.Nm_per_kg(DB.motors["cubemars-ak40-10-v3"]) == pytest.approx(4.1 / 0.19)
    assert adb.usd_per_Nm(DB.motors["pololu-25d-12v-9.7-hp-enc"], 764, 12.0, DB.controllers["pololu-drv8874-4035"]) > 0


def test_compatibility():
    sf, c610 = DB.controllers["simplefoc-mini-v1"], DB.controllers["dji-c610"]
    assert any("brushed" in i for i in adb.compatible(DB.motors["pololu-37d-24v-19-enc"], sf))
    assert any("DIY" in i for i in adb.compatible(DB.motors["iflight-gm3506-as5048a"], sf, 12.0))
    assert any("over" in i for i in adb.compatible(DB.motors["iflight-gm3506-as5048a"], sf, 29.4))
    assert any("unknown" in i for i in adb.compatible(DB.motors["dji-m2006-p36"], c610, 29.4))
    assert adb.compatible(DB.motors["pololu-25d-12v-9.7-hp-enc"], DB.controllers["basicmicro-roboclaw-2x7a"], 12.0) == []


def test_gaps_report(tmp_path):
    g = adb.gaps(DB)
    assert "price_usd" in g["motors:generic-jgb37-520-24v"]
    assert "speed_noload_rpm" in g["motors:lk-ms3506-v3"]
    assert "v_max_V" in g["controllers:dji-c610"]
    adb.write_gaps_csv(DB, tmp_path / "gaps.csv")
    assert (tmp_path / "gaps.csv").read_text().count("\n") == len(g) + 1


def test_motor_tests_link_to_motors():
    assert len(DB.motor_tests) > 100
    linked = [t for t in DB.motor_tests.values() if t.get("motor_id")]
    assert linked and all(t["motor_id"] in DB.motors for t in linked)
    m = linked[0]["motor_id"]
    assert DB.tests_of(m) and all(t.get("prov_default") == "third_party" for t in DB.tests_of(m))
    assert all(t.get("eff_max") is None or 0 < t["eff_max"] <= 1 for t in DB.motor_tests.values())


def test_table_round_trip(tmp_path):
    for f in Path(adb.HERE).glob("*.csv"):
        shutil.copy(f, tmp_path / f.name)
    for name in ("motors", "servos", "controllers", "computers", "cameras", "sources"):
        adb.write_table(DB, name, tmp_path)
    again = adb.load(tmp_path)
    assert adb.validate(again) == []
    assert again.motors["cubemars-ak40-10-v3"] == DB.motors["cubemars-ak40-10-v3"]
    assert again.cameras["luxonis-oak-ffc-4p"] == DB.cameras["luxonis-oak-ffc-4p"]


def test_computers_and_cameras_cite_sources():
    assert len(DB.computers) >= 15 and len(DB.cameras) >= 15
    for p in DB.all_parts():
        assert p["source_ids"] and all(s in DB.sources for s in p["source_ids"]), p["id"]
        assert p["date_checked"], p["id"]
    k = DB.computers["nvidia-jetson-orin-nano-super-devkit"]
    assert k["ubuntu_2404"] == "yes" and k.prov("v_in_min_V") == "forum" and k.prov("price_usd") == "press"


def test_validate_catches_bad_computer_and_camera_rows():
    bad = adb.load()
    bad.computers["raspberrypi-pi5-8gb"]["v_in_min_V"] = 9.0                  # above its 5.1 V maximum
    bad.cameras["econ-ecam25-cuonx"]["hosts"] = ["jetson_orin", "toaster"]
    bad.cameras["arducam-b0492n-ar0234-stereo-jetson"]["stereo_sync"] = None
    errs = "\n".join(adb.validate(bad))
    assert "v_in_min_V > v_in_max_V" in errs and "toaster" in errs and "stereo_kit without stereo_sync" in errs


def test_compute_check_scales_by_single_thread_speed():
    nano = DB.computers["nvidia-jetson-orin-nano-super-devkit"]
    req = adb.ComputeRequirement("x", load_ref_cores=1.0, ref_gb6_single=2921, ref_7zip_single=7412)
    lo, hi = adb.cpu_ratio(nano, req)
    assert lo == pytest.approx(7412 / 2464) and hi == pytest.approx(2921 / 810)
    assert adb.cores_needed(nano, req) == pytest.approx((lo, hi))
    cpu = lambda load: next(c for c in adb.check_compute(nano, adb.ComputeRequirement(  # noqa: E731
        "x", load_ref_cores=load, ref_gb6_single=2921, ref_7zip_single=7412)) if c.name == "CPU")
    assert cpu(1.0).status == "PASS"                       # 3.0-3.6 of 4.5 cores
    assert cpu(1.4).status == "UNKNOWN"                    # 4.2-5.1: the brackets straddle the cap
    assert cpu(2.0).status == "FAIL"
    rock = DB.computers["radxa-rock-5b-plus-8gb"]
    assert adb.effective_cores(rock) == pytest.approx(4 + 0.35 * 4)
    ok = adb.check_compute(DB.computers["raspberrypi-pi5-8gb"],
                           adb.ComputeRequirement("y", ubuntu_2404=True, csi_cameras_min=2, v_rail_V=12.0))
    assert {c.name: c.status for c in ok} == {"Ubuntu 24.04": "PASS", "CSI cameras": "PASS", "input voltage": "FAIL"}


def test_camera_checks():
    req = adb.CameraRequirement("catch", global_shutter=True, color=True, fps_min=60, res_min=(640, 400), hw_sync=True)
    assert adb.passes(adb.check_camera(DB.cameras["luxonis-oak-ffc-ov9782"], req)) == "PASS"
    st = lambda pid, name: next(c.status for c in adb.check_camera(DB.cameras[pid], req) if c.name == name)  # noqa: E731
    assert st("arducam-ov9281-mono-pi", "color") == "FAIL"
    assert st("arducam-b0331-ov9782-quad", "frame rate") == "FAIL"           # 45 fps with four sensors
    assert st("arducam-ar0234-xisp-jetson", "hardware sync") == "FAIL"
    # a stereo kit's side-by-side modes count per sensor: 2560x720@93 is 1280x720 at 93 fps
    assert (1280, 720, 93.0) in adb.camera_modes(DB.cameras["arducam-b0492n-ar0234-stereo-jetson"])
    assert st("arducam-b0492n-ar0234-stereo-jetson", "frame rate") == "PASS"


def test_camera_fits_its_hosts():
    oak, econ = DB.cameras["luxonis-oak-ffc-4p"], DB.cameras["econ-ecam25-cuonx"]
    assert adb.camera_fits(oak, DB.computers["generic-ryzen7-8845hs-minipc"])     # USB, port count unknown
    assert adb.camera_fits(oak, DB.computers["raspberrypi-pi5-8gb"])
    assert adb.camera_fits(econ, DB.computers["nvidia-jetson-orin-nano-super-devkit"])
    assert not adb.camera_fits(econ, DB.computers["raspberrypi-pi5-8gb"])


@pytest.mark.skipif(not (SIM / "catalog.py").exists(), reason="omni-robot sim not next to the database")
def test_export_matches_the_sim_catalog():
    cat = adb.sim_catalog(SIM)
    ak = adb.to_drive_motor(cat, DB.motors["cubemars-ak40-10-v3"])
    ref = cat.DRIVE_MOTORS["AK40-10"]
    for k in ("kt", "gear", "r_ll", "i_peak", "noload_rpm", "v_rated", "gear_eff", "mass", "price"):
        assert getattr(ak, k) == pytest.approx(getattr(ref, k), rel=1e-3), k
    p37 = adb.to_drive_motor(cat, DB.motors["pololu-37d-24v-19-enc"], DB.controllers["pololu-drv8874-4035"], i_peak=3.0)
    ref = cat.DRIVE_MOTORS["Pololu-37D-19"]
    for k in ("kt", "r_ll", "noload_rpm", "gear"):
        assert getattr(p37, k) == pytest.approx(getattr(ref, k), rel=0.02), k
    f = adb.to_feed_motor(cat, DB.motors["pololu-25d-12v-9.7-hp-enc"], DB.controllers["pololu-drv8874-4035"], i_limit=2.1)
    ref = cat.FEED_MOTORS["Pololu-25D-9.7"]
    for k in ("r", "kt", "ke", "friction", "price", "i_limit", "v_supply"):      # the catalog rounds 3.9 kg cm to 0.382
        assert getattr(f, k) == pytest.approx(getattr(ref, k), rel=3e-3), k
    assert f.torque_at(80.0) == pytest.approx(ref.torque_at(80.0), rel=3e-3)
    ms = adb.to_feed_motor(cat, DB.motors["lk-ms4005-v3"])
    ref = cat.FEED_MOTORS["LK-MS4005"]
    assert ms.torque_at(80.0) == pytest.approx(ref.torque_at(80.0), rel=1e-3)
    fly = adb.to_flywheel_motor(cat, DB.motors["tmotor-f90-2806.5-1300"])
    ref = cat.FLYWHEEL_MOTORS["F90-2806.5-1300"]
    assert (fly.kv, fly.r_m, fly.i0, fly.i_max) == (ref.kv, ref.r_m, ref.i0, ref.i_max)
    esc = adb.to_esc(cat, DB.controllers["tbs-lucid-8s-60a-4in1"])
    assert esc.current_limit == 25.0 and esc.v_max > 29.4
