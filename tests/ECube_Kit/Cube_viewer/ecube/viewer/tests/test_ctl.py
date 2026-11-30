"""Tests for ecube_ctl.py black-box download parsing (no hardware)."""
import csv

import ecube_ctl as ctl

# The exact formats produced by bbFormat() in the firmware
# (see test_blackbox_roundtrip_all_types in firmware/test/test_recovery/test_main.cpp).
DUMP = [
    "123,0.01,0,1,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,0",   # live stream line: ignored
    "# event LIFTED state=LIFTED none h=5.2m max=5.2m",         # info line: ignored
    "!B,10,7,crash/watchdog,1,3,1234ABCD",
    "!E,1000,ARMED,ARMED,1,none h=0.0m max=0.0m",
    "!E,9000,LIFTED,LIFTED,3,none h=5.1m max=5.1m",
    "!S,20,0.0100,nan,1.0000,nan,-2.500,nan,20.00,nan,nan,1000.50,nan,12.25,nan,2",
    "!E,21500,DEPLOY,DEPLOYED,5,freefall h=29.8m, max=30.1m",   # comma inside the text
    "!E,30000,LANDED,LANDED,6,freefall h=0.4m max=30.1m",
    "!END,3,6,0",
]


def test_dump_parsing_and_completeness():
    d = ctl.Dump()
    for line in DUMP:
        d.feed(line)
    assert d.done and d.complete()
    assert d.file == 3 and len(d.samples) == 1 and len(d.events) == 4 and len(d.boots) == 1
    assert d.samples[0]["alt"] == "12.25" and d.samples[0]["state"] == "2"
    assert d.events[2]["text"] == "freefall h=29.8m, max=30.1m"


def test_incomplete_dump_is_detected():
    d = ctl.Dump()
    for line in DUMP[:4] + DUMP[-1:]:  # lost lines on the link
        d.feed(line)
    assert d.done and not d.complete()


def test_error_reply():
    d = ctl.Dump()
    d.feed("!ERR,not while armed or in flight")
    assert d.done and d.error == "not while armed or in flight" and not d.complete()


def test_summary_mentions_deploy_delay_and_reset():
    d = ctl.Dump()
    for line in DUMP:
        d.feed(line)
    text = "\n".join(ctl.summarize(d))
    assert "reset: crash/watchdog, crash streak 3" in text
    assert "SAFE MODE" in text
    assert "DEPLOY" in text and "(12.5 s after lift)" in text
    assert "LANDED" in text


def test_write_csv(tmp_path):
    d = ctl.Dump()
    for line in DUMP:
        d.feed(line)
    paths = d.write(str(tmp_path), d.file)
    assert [p.split("_")[-1] for p in paths] == ["samples.csv", "events.csv", "boots.csv"]
    with open(paths[0]) as f:
        rows = list(csv.DictReader(f))
    assert list(rows[0]) == ctl.SAMPLE_FIELDS and rows[0]["pres"] == "1000.50"
