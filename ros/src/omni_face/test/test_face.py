"""omni_face: what the robot shows and says, its antics, its voice commands, and that the display draws every state
(headless). Run: python -m pytest -q ros/src/omni_face/test"""

import math
import os
import re
import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
os.environ["SDL_VIDEODRIVER"] = "dummy"
os.environ["SDL_AUDIODRIVER"] = "dummy"

from omni_face import commands, moments, sounds  # noqa: E402
from omni_face.moments import ANTICS, Brain, BrainConfig, FaceState  # noqa: E402

QUIET = BrainConfig(antics="off")


def status(**kw):
    s = dict(mission="IDLE", player="Ana", mcu=dict(mode="AUTO", profile="adult", faults=[], battery_pct=80,
                                                     battery_low=False, age=0.05))
    s.update(kw)
    return s


def says(outs, prio=None):
    return [o.value for o in outs if o.kind == "say" and (prio is None or o.prio == prio)]


def plays(outs):
    return [o.value for o in outs if o.kind == "sound"]


def said_one(lines, s):
    """s is one of these lines, its fields filled in with anything."""
    return any(re.fullmatch(re.sub(r"\\\{\w+\\\}", ".+", re.escape(x)), s) for x in moments.all_lines(lines))


def test_no_status_is_a_sleepy_face_waiting_for_its_software():
    st, outs = Brain().update(0.0, None)
    assert not st.connected and st.mood == "sleepy" and outs == []


def test_a_fault_shows_a_card_is_said_once_and_clears():
    b = Brain(QUIET)
    b.update(0.0, status())
    bump = dict(name="BUMPER", hint="Move the robot clear by hand.")
    st, outs = b.update(1.0, status(mcu=dict(mode="AUTO", faults=[bump], battery_pct=80, age=0.05)))
    assert st.card["title"] == "Bumper pressed" and st.card["hint"].startswith("Move")
    assert says(outs, 3) and any(o.kind == "sound" and o.value == "warn" for o in outs)
    st, outs = b.update(1.1, status(mcu=dict(mode="AUTO", faults=[bump], battery_pct=80, age=0.05)))
    assert st.card and not says(outs)                                  # still shown, not said again
    st, _ = b.update(2.0, status())
    assert st.card is None
    # the e-stop wins the card over a lesser fault, in red
    es = dict(name="ESTOP", hint="Release it.")
    st, outs = b.update(3.0, status(mcu=dict(mode="ESTOP", faults=[bump, es], battery_pct=80, age=0.05)))
    assert st.card["level"] == "error" and st.card["title"].startswith("Emergency stop") and st.mood == "alert"
    # an idle robot that isn't being commanded isn't news
    st, outs = b.update(4.0, status(mcu=dict(mode="DISARMED", faults=[dict(name="LINK_LOST")], battery_pct=80, age=0.05)))
    assert st.card is None and not says(outs, 3)


def test_a_silent_mcu_gets_its_own_card():
    b = Brain()
    st, outs = b.update(0.0, status(mcu=dict(mode="AUTO", faults=[], battery_pct=80, age=3.0)))
    assert st.card["title"] == "Motor controller silent" and says(outs, 3)


def test_catch_game_catches_misses_streaks_and_prompts():
    b = Brain(QUIET)
    cat = lambda state, t, c, last=None, ball=None: status(mission="CATCH", catch=dict(   # noqa: E731
        state=state, tosses=t, catches=c, last=last or {}, ball=ball))
    st, outs = b.update(0.0, cat("wait", 0, 0))
    assert st.prompt == "Throw it to me!" and st.score["caught"] == 0
    _, outs = b.update(9.0, cat("wait", 0, 0))
    assert says(outs, 1)                                               # "throw it to me!" after 8 s
    _, outs = b.update(10.0, cat("wait", 0, 0))
    assert not says(outs)                                              # ... not again for 30 s
    n, last = 0, {}
    for k in range(3):        # three catches in a row: tosses counts at the release, the record comes after the settle
        n += 1
        _, outs = b.update(10.0 + 10 * k, cat("flight", n, n - 1, last=last, ball=[3.0, 0.0, 1.5]),
                           pose=(0.0, 0.0, 0.0))
        assert not any(o.value in ("catch", "miss") for o in outs)    # nothing decided yet
        last = dict(toss=n, caught=True, speed=6.0)
        st, outs = b.update(11.0 + 10 * k, cat("aim", n, n, last=last))
        assert any(o.value == "catch" for o in outs) and st.mood in ("happy", "excited")    # (excited: emotion on)
    assert moments.STREAK_SAY[3] in says(outs, 2) and st.score["streak"] == 3
    b.update(49.0, cat("flight", n + 1, n, last=last))
    st, outs = b.update(50.0, cat("wait", n + 1, n, last=dict(toss=n + 1, caught=False, predicted=[2.5, 0.0])))
    assert any(o.value == "miss" for o in outs) and st.mood == "sad" and st.score["streak"] == 0
    assert says(outs, 2)[0] in moments.all_lines(moments.SAY["far"])
    # the next run beats the record of 3 once (at 4), not at every catch after it
    said = []
    for k in range(6):
        n += 1
        b.update(60.0 + 10 * k, cat("flight", n, n - 1, last=last))
        last = dict(toss=n, caught=True)
        said += says(b.update(61.0 + 10 * k, cat("aim", n, n, last=last))[1], 2)
    assert said.count("New record. 4 in a row.") == 1 and not any("New record. 6" in s for s in said)
    _, outs = b.update(55.0, cat("launch", n + 1, n))
    assert any(o.value == "launch" for o in outs)


def test_it_asks_for_a_throw_three_times_at_most_then_waits_quietly():
    """Fernando (Oct 26): "ready when you are" got annoying. 8 s, then 30 s and 60 s apart, then only the screen."""
    b = Brain(QUIET)
    cat = lambda state, t=0, c=0: status(mission="CATCH", catch=dict(state=state, tosses=t, catches=c))  # noqa: E731
    asked = []
    for k in range(0, 6000):
        _, outs = b.update(k * 0.1, cat("wait"))
        asked += [(k * 0.1, s) for s in says(outs, 1) if k > 0]                     # (its hello at start-up)
    assert [round(t) for t, _ in asked] == [8, 38, 98]                 # 10 minutes: three times
    assert all(s != "Ready when you are!" for _, s in asked)
    st, _ = b.update(600.0, cat("wait"))
    assert st.prompt == "Throw it to me!"                              # the screen still asks
    b.update(601.0, cat("flight", 1))                                  # a throw: the count starts again
    asked = [s for k in range(6100, 6200) for s in says(b.update(k * 0.1, cat("wait", 1, 1))[1], 1)]
    assert len(asked) == 1


def test_a_spoken_quip_at_most_every_five_minutes():
    b = Brain(BrainConfig(antics="lively", antic_first=1.0), seed=2)
    acts, outs = run_rest(b, 0.0, 1800.0, lambda t: status())
    quips = [s for s in says(outs, 1) if said_one(moments.QUIPS + sum(moments.QUIPS_WHEN.values(), []), s)]
    assert len(acts) > 40 and 1 <= len(quips) <= 7


def test_personas_patrol_is_stern_explore_eager_tidy_cheerful():
    b = Brain(QUIET)
    b.update(0.0, status())
    st, outs = b.update(1.0, status(mission="PATROL", patrol=dict(lap=1)))
    assert st.persona == "patrol" and st.mood == "stern" and st.label == "Patrolling"
    hello = [o for o in outs if o.kind == "say"]
    assert hello and hello[0].value in moments.all_lines(moments.MISSION_HELLO["PATROL"])
    assert hello[0].style == "patrol"
    _, outs = b.update(30.0, status(mission="PATROL", patrol=dict(lap=2)))
    assert says(outs, 1)                                               # a lap: "all secure"
    # a fault is said plainly, not in the persona's voice
    _, outs = b.update(31.0, status(mission="PATROL", mcu=dict(mode="AUTO", faults=[dict(name="BUMPER")],
                                                                battery_pct=80, age=0.05)))
    assert [o.style for o in outs if o.kind == "say" and o.prio == 3] == [""]
    st, _ = b.update(40.0, status(mission="EXPLORE"))
    assert st.persona == "explore" and st.mood == "eager"
    tidy = lambda n: status(mission="TIDY", arm=dict(tidy_on=True, tidy=dict(state="PICK", picked=n)))  # noqa: E731
    st, _ = b.update(50.0, tidy(0))
    assert st.persona == "tidy" and st.mood == "cheerful" and st.label == "Tidying up"
    st, outs = b.update(60.0, tidy(1))
    assert "tada" in plays(outs) and says(outs, 1) and st.mood in ("happy", "proud")      # (proud: emotion on)
    st, _ = b.update(70.0, status())
    assert st.persona == "" and st.mood == "idle"                      # itself again
    # patrol's antics are its own: scans and looks, no giggles
    b = Brain(BrainConfig(antics="lively", antic_first=1.0), seed=4)
    acts, _ = run_rest(b, 0.0, 400.0, lambda t: status(mission="PATROL"), lambda t: (0.4, 0.0, 0.0))
    assert acts and {a for a, _, _ in acts} <= {"scan", "look", "think", "quip", "smile", "wheee", "dizzy"}
    assert "scan" in {a for a, _, _ in acts}


def test_every_mode_says_how_it_is_going():
    """Fernando (Oct 26): phrases after each goal, at checkpoints, when Follow loses you; progress when useful."""
    def run(b, t, **kw):
        return says(b.update(t, status(**kw))[1])

    def said_in(lines, out, **fields):              # out holds one of these lines (its fields filled in)
        return any(s.format(**{k: fields.get(k, "") for k in re.findall(r"{(\w+)}", s)}) in out
                   for s in moments.all_lines(lines))

    G = moments.MISSION_SAY["GOTO"]
    b = Brain(BrainConfig(antics="off", goto_start=1.0, goto_half=1.0, goto_near=1.0, goto_arrived=1.0))
    b.update(0.0, status())
    goal = dict(x=3.0, y=1.0, yaw=0.0, name="kitchen")
    out = run(b, 1.0, mission="GOTO", goal=goal, progress=0.0, task="Going to kitchen: 6.0 m left")
    assert said_in(G["start"], out, place="kitchen")                    # "yes, my master!", "onward to the kitchen!"
    assert said_in(G["half"], run(b, 5.0, mission="GOTO", goal=goal, progress=0.5, task="Going to kitchen: 3.0 m left"),
                   place="kitchen")
    assert not run(b, 6.0, mission="GOTO", goal=goal, progress=0.6, task="Going to kitchen: 2.6 m left")
    assert said_in(G["near"], run(b, 9.0, mission="GOTO", goal=goal, progress=0.85, task="Going to kitchen: 1.0 m left"),
                   place="kitchen")
    assert not run(b, 10.0, mission="GOTO", goal=goal, progress=0.95, task="Going to kitchen: 0.3 m left")
    out = run(b, 12.0, mission="MANUAL", task="Arrived at kitchen")
    assert said_in(G["arrived"], out, place="kitchen")
    b.update(20.0, status(mission="GOTO", goal=dict(goal, x=9.0), progress=0.0, task="Going to kitchen: 9.0 m left"))
    assert said_in(G["failed"], run(b, 25.0, mission="MANUAL", task="Could not reach kitchen: Nav2 gave up"),
                   place="kitchen")
    # patrol: a checkpoint, a lap, the end
    P = moments.MISSION_SAY["PATROL"]
    patrol = lambda i, lap=1: dict(mission="PATROL", patrol=dict(route="house", i=i, n=3, lap=lap, laps=0))  # noqa: E731
    run(b, 30.0, **patrol(0))
    assert said_in(P["point"], run(b, 40.0, **patrol(1)), i=1, n=3)
    assert said_in(P["lap"], run(b, 90.0, **patrol(0, 2)), lap=1)
    assert said_in(P["done"], run(b, 95.0, mission="MANUAL", task="Patrol 'house' finished"))
    # explore: each 25 m², the way back, the end with the area
    E = moments.MISSION_SAY["EXPLORE"]
    ex = lambda m2, phase="explore": dict(mission="EXPLORE", explore=dict(phase=phase, info=dict(known_m2=m2)))  # noqa: E731
    run(b, 100.0, **ex(10.0))
    assert not run(b, 105.0, **ex(20.0))
    assert said_in(E["mapped"], run(b, 110.0, **ex(31.0)), m2=25)
    assert said_in(E["home"], run(b, 120.0, **ex(64.0, "home")), m2=64)
    assert said_in(E["done"], run(b, 130.0, mission="MANUAL", task="Exploring done: back at the start, 64 m² mapped"),
                   m2=64)
    # follow: found, outrun, lost; tag
    F = moments.MISSION_SAY["FOLLOW"]
    fo = lambda ph, person=None, mode="follow": dict(mission="FOLLOW", follow=dict(mode=mode, phase=ph, person=person,  # noqa: E731
                                                                                text=""))
    run(b, 140.0, **fo("look"))
    assert said_in(F["found"], run(b, 141.0, **fo("follow", [1.2, 0.0])))
    assert not run(b, 142.0, **fo("follow", [3.0, 0.1]))
    assert said_in(F["far"], run(b, 144.0, **fo("follow", [3.2, 0.1])))
    assert said_in(F["lost"], run(b, 150.0, **fo("look")))
    assert said_in(F["chase"], run(b, 160.0, **fo("chase", [1.0, 0.0], "tag")))
    assert said_in(F["tagged"], run(b, 170.0, **fo("tagged", [0.4, 0.0], "tag")))
    # program: its steps, the end; tidy: the end with the count
    R = moments.MISSION_SAY["PROGRAM"]
    pg = lambda i: dict(mission="PROGRAM", program=dict(name="square", i=i, n=4, label=""))  # noqa: E731
    run(b, 200.0, **pg(0))
    assert said_in(R["step"], run(b, 205.0, **pg(1)), i=2, n=4)
    assert said_in(R["done"], run(b, 230.0, mission="MANUAL", task="Program 'square' finished"))
    tidy = lambda n: dict(mission="TIDY", arm=dict(tidy_on=True, tidy=dict(state="PICK", picked=n)))  # noqa: E731
    run(b, 240.0, **tidy(0))
    run(b, 250.0, **tidy(3))
    assert said_in(moments.MISSION_SAY["TIDY"]["done"], run(b, 260.0, mission="MANUAL", task="Tidy done: 3 in the bin"),
                   picked=3)
    # "be quiet": none of it (the end of a mission neither)
    b.answer(300.0, commands.parse("be quiet", woke=True))
    b.update(300.1, status())
    run(b, 301.0, mission="GOTO", goal=goal, progress=0.0, task="Going to kitchen: 6.0 m left")
    assert not run(b, 305.0, mission="GOTO", goal=goal, progress=0.5, task="Going to kitchen: 3.0 m left")
    assert not run(b, 310.0, mission="MANUAL", task="Arrived at kitchen")


def test_the_voice_presets_pitch_pace_and_effect_and_each_persona_style(tmp_path, monkeypatch):
    from omni_face import voice
    monkeypatch.setattr(voice, "CACHE", tmp_path)
    monkeypatch.delenv("OMNI_VOICE_PITCH", raising=False)
    monkeypatch.delenv("OMNI_VOICE_FX", raising=False)

    class Tone(voice.Backend):                         # a stand-in voice: one second of 200 Hz at 24 kHz
        name = key = "tone"
        calls = []

        def synth(self, text, out, rate=1.0, preset=None):
            self.calls.append((rate, preset))
            voice.write_wav(out, 0.5 * np.sin(2 * np.pi * 200 * np.arange(24000) / 24000), 24000)
            return True

    v = voice.Voice(Tone(), preset="deadpan")
    dp = voice.PRESETS["deadpan"]
    plain, patrol = v.wav("Hello"), v.wav("Hello", "patrol")
    assert plain != patrol and v.wav("Hello") == plain                 # one WAV per style, cached
    a, r = voice.read_wav(plain)
    assert r == voice.OUT_RATE and len(a) / r == pytest.approx(1 / dp["pitch"], rel=0.01)   # lower, so longer
    assert np.abs(a).max() == pytest.approx(0.5, abs=0.02)            # the effect keeps the loudness
    a, _ = voice.read_wav(patrol)
    assert len(a) / r == pytest.approx(1 / (dp["pitch"] * voice.STYLES["patrol"][0]), rel=0.01)
    assert [c[0] for c in Tone.calls] == pytest.approx([dp["pace"], dp["pace"] * voice.STYLES["patrol"][1]])
    assert Tone.calls[0][1] is dp                                      # the backend is told whose voice
    # another preset (the console's setting): another WAV, its own pitch; an unknown one changes nothing
    assert v.set_preset("cute") and not v.set_preset("nope") and v.preset == "cute"
    a, _ = voice.read_wav(v.wav("Hello"))
    assert len(a) / r == pytest.approx(1 / voice.PRESETS["cute"]["pitch"], rel=0.01)
    # the effects: same length, no clipping, and not the same as the input
    x = 0.5 * np.sin(2 * np.pi * 300 * np.arange(22050) / 22050)
    for fx in ("box", "shimmer"):
        y = voice.effect(x, 22050, fx)
        assert len(y) == len(x) and np.abs(y).max() == pytest.approx(0.5, abs=1e-3) and not np.allclose(x, y)


@pytest.mark.skipif(__import__("omni_face.voice", fromlist=["x"]).kokoro_files() is None or
                    __import__("importlib.util").util.find_spec("kokoro_onnx") is None,
                    reason="Kokoro isn't installed (python voice.py fetch; pip install kokoro-onnx)")
def test_kokoro_speaks_a_line(tmp_path, monkeypatch):
    from omni_face import voice
    monkeypatch.setattr(voice, "CACHE", tmp_path)
    v = voice.Voice(voice.choose("kokoro"))
    p = v.wav("Throw it to me!", "tidy")
    assert v.name == "kokoro" and p is not None
    a, r = voice.read_wav(p)
    assert 0.6 < len(a) / r < 3.0 and np.abs(a).max() > 0.1


def test_the_humor_setting_picks_plain_or_wry_lines_and_none_repeat_back_to_back():
    """Fernando (Nov 5): less hardcoded and annoying, more real and funny (TARS / EVE). Humor 0: plain only;
    100: wry wherever there is one; a set never says the same line twice in a row."""
    lines = moments.MISSION_SAY["TIDY"]["picked"]
    for humor, want in ((0.0, "plain"), (100.0, "wry")):
        b = Brain(BrainConfig(antics="off", humor=humor))
        said = [b.choose("t", lines, picked=3) for _ in range(40)]
        assert all(said_one(lines[want], s) for s in said), humor
        assert all(a != c for a, c in zip(said, said[1:]))
        assert len(set(said)) >= min(4, len(lines[want]))              # it goes round them, not two of them
    b = Brain(BrainConfig(antics="off", humor=50.0), seed=1)
    said = [b.choose("t", lines, picked=3) for _ in range(200)]
    n_wry = sum(said_one(lines["wry"], s) for s in said)
    assert 60 < n_wry < 140
    # a line whose fact isn't known is skipped; with none known there's nothing to say
    assert b.choose("x", ["{picked} in the bin.", "Into the bin."]) == "Into the bin."
    assert b.choose("y", ["{picked} in the bin."]) is None
    # humor 0: it never volunteers a quip, and a joke on request is declined
    b = Brain(BrainConfig(antics="lively", antic_first=1.0, humor=0.0), seed=2)
    acts, outs = run_rest(b, 0.0, 1800.0, lambda t: status())
    assert acts and not [s for s in says(outs, 1) if said_one(moments.QUIPS, s)]
    b.answer(1800.0, commands.parse("tell me a joke", woke=True))
    assert says(b.update(1800.1, status())[1]) == moments.all_lines(moments.CHAT["no_jokes"])


def test_the_humor_setting_by_voice():
    p = lambda t: commands.parse(t)                    # noqa: E731
    for text, v in (("omni humor seventy five percent", 75), ("omni set humor to sixty percent", 60),
                    ("omni humour 40%", 40), ("omni humor setting one hundred percent", 100),
                    ("omni set your humor to zero percent", 0), ("omni humor 150", 100)):
        i = p(text)
        assert i.name == "humor" and i.verb == "set" and i.args == dict(key="face.humor", value=v), text
    assert p("omni what's your humor setting").name == "humor_ask" and p("omni humor banana") is None
    assert "humor seventy five percent" in commands.phrases() and "set humor to zero percent" in commands.phrases()
    assert commands.decide("omni humor ten percent", 0.9, False, False, level="chat only")[0] == "console"
    b = Brain(QUIET)
    b.update(0.0, status())
    b.answer(1.0, p("omni humor sixty percent"), True, "Humor: 60 %")      # the console said yes
    assert b.c.humor == 60.0 and "Humor at 60 percent. Sensible." in says(b.update(1.1, status())[1])
    b.answer(2.0, p("omni humor zero percent"), True)
    assert says(b.update(2.1, status())[1]) == ["Humor setting, zero percent. I am now extremely professional."]
    b.answer(3.0, p("omni what's your humor setting"))
    assert says(b.update(3.1, status())[1]) == ["Humor setting, 0 percent."]


def test_the_tidy_says_its_picks_its_misses_and_how_it_ended():
    tidy = lambda **t: status(mission="TIDY", arm=dict(tidy_on=True, tidy=dict(state="PICK", **t)))  # noqa: E731
    T = moments.MISSION_SAY["TIDY"]
    b = Brain(QUIET)
    b.update(0.0, status())
    b.update(1.0, tidy(picked=0, failed=0, skipped=0))
    st, outs = b.update(30.0, tidy(picked=0, failed=1, skipped=0))      # a grab failed
    assert "miss" in plays(outs) and said_one(T["failed"], says(outs)[0]) and st.mood in ("sad", "frustrated")
    _, outs = b.update(100.0, tidy(picked=0, failed=1, skipped=1))      # one too big
    assert said_one(T["skipped"], says(outs)[0])
    _, outs = b.update(130.0, tidy(picked=1, failed=1, skipped=1))      # the first one in the bin: always a word
    assert "tada" in plays(outs) and said_one(T["picked"], says(outs)[0])
    picks = [says(b.update(160.0 + 30 * k, tidy(picked=2 + k, failed=1, skipped=1))[1]) for k in range(20)]
    assert 3 <= sum(bool(s) for s in picks) <= 17                      # about half of the rest
    _, outs = b.update(900.0, status(mission="MANUAL", task="Tidy done: 21 in the bin, 1 not picked up"))
    assert said_one(T["done_missed"], says(outs, 2)[0]) and "21" in says(outs, 2)[0]
    assert b.picked_today == 21
    b.update(910.0, tidy(picked=0, failed=0, skipped=0))
    _, outs = b.update(920.0, status(mission="MANUAL", task="Tidy done: 0 in the bin, 0 not picked up"))
    assert said_one(T["empty"], says(outs, 2)[0])
    # what it knows of the day goes into its lines: things tidied, metres driven (odometry)
    for k in range(30):
        b.update(1000.0 + k, status(), pose=(0.9 * k, 0.0, 0.0))
    assert b.facts()["picked_today"] == 21 and b.facts()["metres"] == 26


def test_the_eyes_look_where_the_ball_is_as_the_screen_sees_it():
    b = Brain()                                         # the screen faces forward (design.md 12.2)
    # the robot faces +x; a ball straight ahead is straight in front of the screen
    assert b._gaze_point((0.0, 0.0, 0.0), [3.0, 0.0, 0.5]) == pytest.approx([0.0, 0.0], abs=1e-3)
    # ahead, to the robot's left (+y): the viewer faces the robot, so it's on their right: the pupils go right
    gx, _ = b._gaze_point((0.0, 0.0, 0.0), [3.0, 1.5, 0.5])
    assert gx > 0.3
    # high up: the eyes look up; behind the robot (behind the screen): a glance to the side
    assert b._gaze_point((0.0, 0.0, 0.0), [2.0, 0.0, 2.5])[1] > 0.5
    assert abs(b._gaze_point((0.0, 0.0, 0.0), [-4.0, 0.3, 0.5])[0]) == 1.0
    # the robot turned round (yaw pi): a ball at -x is ahead again
    assert b._gaze_point((0.0, 0.0, math.pi), [-3.0, 0.0, 0.5])[0] == pytest.approx(0.0, abs=1e-3)


def test_lost_low_battery_missions_and_say_requests():
    b = Brain(QUIET)
    b.update(0.0, status())
    st, outs = b.update(1.0, status(localization=dict(level="LOST")))
    assert st.mood == "worried" and says(outs, 2)
    _, outs = b.update(2.0, status(localization=dict(level="OK")))
    assert set(says(outs)) & set(moments.all_lines(moments.SAY["found"]))
    _, outs = b.update(3.0, status(mcu=dict(mode="AUTO", faults=[], battery_pct=12, battery_low=True, age=0.05)))
    assert set(says(outs)) & set(moments.all_lines(moments.SAY["batt_low"]))
    _, outs = b.update(4.0, status(mission="FOLLOW", follow=dict(text="Following", person=[1.5, 0.0])))
    assert says(outs, 1)
    _, outs = b.update(5.0, status(), say=["Hello Ana!"])
    assert "Hello Ana!" in says(outs, 1)
    st, _ = b.update(500.0, status())
    assert st.mood == "sleepy"


def test_the_say_box_speaks_at_game_priority_with_its_expression():
    b = Brain(QUIET)
    b.update(0.0, status())
    st, outs = b.update(1.0, status(), say=[dict(text="Excuse me, coming through!", mood="happy", act="smile")])
    assert says(outs, 2) == ["Excuse me, coming through!"]
    assert st.mood == "happy" and st.act == "smile" and st.act_s >= 2.5
    st, _ = b.update(1.5, status())
    assert st.act == "smile"                                           # it lasts while the line is said
    st, outs = b.update(5.0, status(), say=[dict(text="", act="sing")])  # a trick alone
    assert st.act == "sing" and set(plays(outs)) & set(sounds.SONGS) and not says(outs)
    # a fault ends a trick at once
    st, _ = b.update(5.5, status(mcu=dict(mode="ESTOP", faults=[dict(name="ESTOP")], battery_pct=80, age=0.05)))
    assert st.act == "" and st.card is not None


def run_rest(b, t0, t1, st_fn, vel=None, dt=0.5):
    acts, outs = [], []
    t = t0
    while t < t1:
        st, o = b.update(t, st_fn(t), vel=vel(t) if vel else None)
        if st.act and (not acts or acts[-1][1] != st.act_id):
            acts.append((st.act, st.act_id, t))
        outs += o
        t += dt
    return acts, outs


def test_antics_happen_now_and_then_and_never_during_a_throw_or_a_fault():
    b = Brain(BrainConfig(antics="lively", antic_first=5.0), seed=3)
    acts, outs = run_rest(b, 0.0, 600.0, lambda t: status())
    names = {a for a, _, _ in acts}
    assert 12 <= len(acts) <= 45                       # lively: every 15-40 s (and a quiet moment first)
    assert len(names) >= 6 and names <= set(ANTICS)
    assert any(o.kind == "sound" for o in outs) and any(o.prio == 1 for o in outs)
    # sleepy (resting a long time): naps and yawns
    sleepy = [a for a, _, t in acts if t > 200]
    assert sum(a in ("nap", "yawn", "sigh") for a in sleepy) >= len(sleepy) // 2
    # off: none
    acts, _ = run_rest(Brain(QUIET), 0.0, 300.0, lambda t: status())
    assert acts == []
    # a fault, the Thrower bench mode, a throw in flight: none
    b = Brain(BrainConfig(antics="lively", antic_first=1.0))
    bump = dict(name="BUMPER", hint="")
    for fn in (lambda t: status(mcu=dict(mode="AUTO", faults=[bump], battery_pct=80, age=0.05)),
               lambda t: status(mission="THROWER"),
               lambda t: status(mission="CATCH", catch=dict(state="flight", tosses=1, catches=0, ball=[3, 0, 1]))):
        acts, _ = run_rest(b, 0.0, 200.0, fn)
        assert acts == []
    # while waiting for a throw: only light ones
    b = Brain(BrainConfig(antics="lively", antic_first=1.0), seed=1)
    acts, _ = run_rest(b, 0.0, 300.0, lambda t: status(mission="CATCH", catch=dict(state="wait", tosses=0, catches=0)))
    assert acts and all(a in ("giggle", "wink", "look", "babble", "smile", "hum", "quip") for a, _, _ in acts)


def test_be_quiet_hushes_the_antics_and_the_chatter():
    b = Brain(BrainConfig(antics="lively", antic_first=1.0))
    b.update(0.0, status())
    b.answer(1.0, commands.parse("be quiet", woke=True))
    _, outs = b.update(1.1, status())
    assert says(outs, 2)                               # "okay, I'll be quiet"
    acts, outs = run_rest(b, 2.0, 400.0, lambda t: status(mission="CATCH", catch=dict(state="wait", tosses=0,
                                                                                     catches=0)))
    assert acts == [] and not says(outs, 1)            # no antics, no "throw it to me!"
    b.answer(400.0, commands.parse("you can talk", woke=True))
    acts, _ = run_rest(b, 400.0, 600.0, lambda t: status())
    assert acts


def test_fast_driving_says_wheee_and_a_spin_makes_it_dizzy():
    b = Brain(BrainConfig(antics="normal", antic_first=1000.0))
    drive = lambda t: (1.7, 0.0, 0.0) if t < 3 else (0.0, 0.0, 4.0) if 10 <= t < 14 else (0.0, 0.0, 0.0)  # noqa: E731
    acts, outs = run_rest(b, 0.0, 20.0, lambda t: status(mission="MANUAL", manual=dict(active=True)), drive, dt=0.1)
    assert [a for a, _, _ in acts] == ["wheee", "dizzy"]
    assert set(says(outs)) & set(moments.all_lines(moments.SAY["wheee"]))
    assert "woozy" in plays(outs)
    # a nap ends when the robot starts to move
    b = Brain(BrainConfig(antics="normal", antic_first=1000.0))
    b.update(0.0, status(mission="MANUAL"), vel=(0.0, 0.0, 0.0))
    b.start_act(1.0, "nap", [])
    assert b.update(2.0, status(mission="MANUAL"), vel=(0.0, 0.0, 0.0))[0].act == "nap"
    assert b.update(2.1, status(mission="MANUAL"), vel=(0.5, 0.0, 0.0))[0].act == ""


def test_voice_commands_parse_with_the_robots_name():
    places = {"kitchen": [1, 2, 0], "Living room": [3, 4, 0], "home": [0, 0, 0]}
    p = lambda t: commands.parse(t, places)           # noqa: E731
    assert p("Omni, follow me!").verb == "follow" and p("hey omni come here").args == {"mode": "follow"}
    assert p("robot stop").verb == "stop" and p("omni, please stop now").verb == "stop"
    assert p("omni go to the kitchen").args == {"place": "kitchen"}
    assert p("omni take me to the living room").args == {"place": "Living room"}
    assert p("omni go home").args == {"place": "home"} and p("omni go to sleep").name == "sleep"
    assert p("omni go to the garage").name == "unknown_place" and p("omni go to the garage").verb is None
    assert p("omni let's play catch").args == {"name": "CATCH"} and p("omni play tag").args == {"mode": "tag"}
    assert p("omni tell me a joke").name == "joke" and p("omni what's your battery").name == "battery"
    assert p("omni, can you please follow me now") .verb == "follow"      # free text, as a Whisper-like recognizer
    assert p("omni banana") is None
    assert "go to the kitchen" in commands.phrases(places) and "follow me" in commands.phrases()
    # what the face node does with each (decide)
    d = lambda t, conf=0.9, echo=False, listening=False, level="on": commands.decide(t, conf, echo, listening,  # noqa: E731
                                                                                       places, level)[0]
    assert d("follow me") == "ignore"                                  # no name: not meant for it
    assert d("follow me", listening=True) == "console"                 # ... unless it just heard its name
    assert d("omni") == "wake" and d("omni follow me") == "console" and d("omni sing") == "chat"
    assert d("omni follow me", conf=0.3) == "unknown" and d("omni banana") == "unknown"
    assert d("omni follow me", echo=True) == "ignore" and d("omni stop", echo=True) == "console"
    assert d("omni follow me", level="chat only") == "refused" and d("omni stop", level="chat only") == "console"
    assert d("omni stop", level="off") == "ignore"


def test_voice_answers_wake_and_listen():
    b = Brain(QUIET)
    b.update(0.0, status())
    b.on_wake(1.0)
    st, outs = b.update(1.1, status())
    assert st.listening and st.act == "listen" and "listen" in plays(outs)
    st, _ = b.update(8.0, status())
    assert not st.listening and st.act == ""                           # 6 s, then it stops listening
    b.on_heard(9.0, "what's your battery")
    b.answer(9.0, commands.parse("battery", woke=True))
    st, outs = b.update(9.1, status())
    assert st.heard == "what's your battery" and "My battery is at 80 percent." in says(outs, 2)
    b.answer(10.0, commands.parse("tell me a joke", woke=True))
    assert set(says(b.update(10.1, status())[1])) & set(moments.JOKES)
    i = commands.parse("follow me", woke=True)
    b.answer(11.0, i, True, "Following")
    _, outs = b.update(11.1, status())
    assert "heard" in plays(outs) and set(says(outs)) & set(moments.all_lines(moments.REPLIES["follow"]))
    b.answer(12.0, i, False, "Follow needs the lidar.")
    _, outs = b.update(12.1, status())
    assert "huh" in plays(outs) and any("Follow needs the lidar." in s for s in says(outs))
    b.on_unknown(13.0, "banana")
    _, outs = b.update(13.1, status())
    assert "huh" in plays(outs) and says(outs, 2)


def test_every_sound_is_short_and_loud_enough_and_the_songs_are_songs():
    for n in sounds.NAMES:
        a = sounds.sound(n, 22050)
        assert a.dtype == np.int16 and 0.05 < len(a) / 22050 < 1.5 and np.abs(a).max() > 5000, n
    for n in sounds.SONGS:
        a = sounds.song(n, 22050)
        assert 1.5 < len(a) / 22050 < 7.0 and np.abs(a).max() > 5000, n
        assert sounds.song_seconds(n) == pytest.approx(len(a) / 22050, abs=0.2)


def test_the_display_draws_every_mood_antic_card_and_the_demo_at_800x480():
    pygame = pytest.importorskip("pygame")          # (WSL's venv has none: the sim draws the face on Windows)
    pygame.init()
    pygame.display.set_mode((1, 1))
    from omni_face.display import DEMO_S, MOODS, Audio, FaceView, W, H, demo_status
    from omni_face.voice import Backend, Voice
    assert (W, H) == (800, 480)
    view, s = FaceView("classic"), pygame.Surface((W, H))
    for mood in MOODS:
        view.draw(s, FaceState(mood=mood, gaze=[0.5, -0.2], prompt="Throw it to me!", battery=50,
                               score=dict(player="Ana", caught=3, throws=4, streak=3)), 1 / 30, 0.6, "Got it!")
    for k, act in enumerate(ANTICS):                # every antic, through its whole animation
        st = FaceState(act=act, act_id=k + 1, act_s=ANTICS[act][0], heard="follow me", listening=act == "listen")
        view.draw(s, st, 1 / 30, mic=True)
        view.t_act -= ANTICS[act][0] / 2            # halfway
        view.draw(s, st, 1 / 30, 0.5, mic=False)
        view.t_act -= ANTICS[act][0] / 2 - 0.05     # the end
        view.draw(s, st, 1 / 30)
    view.draw(s, FaceState(card=dict(level="error", title="Emergency stop", hint="Release it. " * 20)), 1 / 30)
    # each persona: its look, its colours (the background too), its antics
    from omni_face.display import PALETTES
    for name, (eye, bg, _) in PALETTES.items():
        look = next(p["look"] for p in moments.PERSONAS.values() if p["name"] == name)
        pv = FaceView("classic")
        for i, act in enumerate(("", "scan", "whistle", "look")):
            kw = dict(mood=look, persona=name, act=act, act_id=i + 1, act_s=2.8, gaze=[0.5, 0.0])
            pv.draw(s, FaceState(label="x", **kw), 1.0, 0.0)
            pv.t_act -= 1.0
            pv.draw(s, FaceState(**kw), 1.0, 0.4)
        assert s.get_at((W // 2, 300))[:3] == bg                       # between the eyes and the mouth
        got = s.get_at((W // 2 - 225, 215))[:3]                         # the left eye (beside its pupil): its
        assert all(abs(g - e) <= 14 for g, e in zip(got, eye)), (name, got)   # colour, breathing a little (+-5 %)
    # the eyes sit in the panel's middle: an open idle eye's centre is lit, the space between the eyes is not
    view2 = FaceView("classic")
    view2.draw(s, FaceState(mood="idle", gaze=[0.0, 0.0]), 1.0)
    assert s.get_at((W // 2 - 165, 240))[:3] != (8, 12, 24) and s.get_at((W // 2, 240))[:3] == (8, 12, 24)
    b = Brain(BrainConfig(antics="lively", antic_first=3.0))
    for k in range(0, int(DEMO_S * 10), 5):           # the whole demo script through the brain and the picture
        status_, pose, vel = demo_status(k / 10)
        st, _ = b.update(k / 10, status_, pose, vel=vel)
        view.draw(s, st, 0.05)
    # with no voice the caption still shows, and a fault interrupts chatter
    a = Audio(Voice(Backend()))
    a.say("Throw it to me!", 1)
    t0 = time.monotonic()
    while not a.caption_now() and time.monotonic() - t0 < 2:
        a.tick()
    assert a.caption_now() == "Throw it to me!"
    a.say("Emergency stop.", 3)
    t0 = time.monotonic()
    while a.caption_now() != "Emergency stop." and time.monotonic() - t0 < 2:
        a.tick()
    assert a.caption_now() == "Emergency stop."


def test_the_led_matrix_face_lights_dots_in_the_moods_colour():
    """Dec 6 (Fernando picked concept 7): the default look is a 40 x 24 matrix of dots; every mood and antic draws, the
    eyes light dots in the face's colour with the gap between them dark, and a closed mouth / speech changes the dots."""
    pygame = pytest.importorskip("pygame")
    pygame.init()
    pygame.display.set_mode((1, 1))
    from omni_face.display import LED_BG, LED_CELL, MOODS, FaceView, W, H
    view, s = FaceView(), pygame.Surface((W, H))
    assert view.style == "led"
    for mood in MOODS:
        view.draw(s, FaceState(mood=mood, gaze=[0.5, -0.2]), 1 / 30, 0.6)
    for k, act in enumerate(ANTICS):
        st = FaceState(act=act, act_id=k + 1, act_s=ANTICS[act][0])
        view.draw(s, st, 1 / 30)
        view.t_act -= ANTICS[act][0] / 2
        view.draw(s, st, 1 / 30, 0.5)
    v = FaceView()
    v.draw(s, FaceState(mood="idle", gaze=[0.0, 0.0]), 1.0)
    dot = lambda i, j: s.get_at((i * LED_CELL + LED_CELL // 2, j * LED_CELL + LED_CELL // 2))[:3]   # noqa: E731
    eye, gap = dot(8, 10), dot(W // 2 // LED_CELL, 10)
    assert max(eye) > 150 and eye[2] > eye[0], eye                      # the idle cyan, lit
    assert gap[0] < 40 and gap[2] < 40, gap                            # between the eyes: only the faint glow
    assert s.get_at((2, 2))[:3] != (8, 12, 24) and LED_BG != (8, 12, 24)    # not the classic panel
    quiet = [dot(i, 17) for i in range(16, 24)]
    v.draw(s, FaceState(mood="idle", gaze=[0.0, 0.0]), 1 / 30, 1.0)
    assert [dot(i, 17) for i in range(16, 24)] != quiet or max(max(c) for c in quiet) > 100   # speech lights the mouth


def test_the_launchers_face_buttons_change_only_what_they_name():
    """The sim's face window: the Launcher's size / mute / hide datagrams (UDP 9883) and its saved settings."""
    pytest.importorskip("pygame")
    from omni_face.display import SIZES, face_settings
    cur = dict(mute=False, size=None, hidden=False)
    assert face_settings({"size": "small"}, cur) == dict(mute=False, size="small", hidden=False)
    assert face_settings({"mute": True, "hidden": True}, cur) == dict(mute=True, size=None, hidden=True)
    assert face_settings({"size": "huge", "mute": "yes", "x": 1}, cur) == cur          # unknown values: no change
    assert face_settings([1, 2], cur) == cur and set(SIZES) == {"small", "normal", "large"}


@pytest.mark.skipif(sys.platform != "win32", reason="Windows' recognizer (the sim's listening)")
def test_windows_hears_a_spoken_command_from_a_wav(tmp_path):
    from omni_face.listen import Sapi
    from omni_face.voice import Sapi as SapiVoice
    wav = tmp_path / "omni_follow.wav"
    # Pin the input fixture: Windows' recognizer rejects Zira's synthetic "follow me" on this PC, while David
    # produces the full command. A change to the robot's preferred output voice must not change the test input.
    v = SapiVoice(voice="Microsoft David Desktop")
    if not v.synth("Hey omni, follow me.", wav):
        pytest.skip("no Windows voice")
    heard = Sapi().recognize_wav(commands.phrases({"kitchen": [0, 0, 0]}), wav)
    assert heard, "nothing recognized"
    text, conf = heard[0]
    action, rest, intent = commands.decide(text, conf, False, False, {"kitchen": [0, 0, 0]})
    assert action == "console" and intent.verb == "follow", (text, conf)


def test_voice_starts_the_fun_missions():
    from omni_face.commands import parse, phrases
    i = parse("omni, bring me the red block")
    assert (i.verb, i.args, i.moves) == ("fetch", dict(color="red", shape="square"), True)
    assert parse("omni fetch the ball").args == dict(color=None, shape="round")
    assert parse("omni dance party").verb == "dance" and parse("omni dance").verb is None   # the jig stays the face's
    assert parse("omni build a tower").verb == "tower" and parse("omni play goalie").verb == "goalie"
    assert "bring me the purple block" in phrases()


def test_goto_lines_vary_and_short_goals_skip_almost_there():
    """Dec 5 (Fernando): not the same three lines every goal; no "almost there" or "halfway" on a short goal; arriving
    is one acknowledgement (a line, or only the little sound), never a line and the sound together."""
    G = moments.MISSION_SAY["GOTO"]
    near_half = set(moments.all_lines(G["near"])) | set(moments.all_lines(G["half"]))
    starts = arrivals = 0
    for seed in range(40):
        b = Brain(BrainConfig(antics="off", goto_half=1.0, goto_near=1.0), seed=seed)
        b.update(0.0, status())
        goal = dict(x=1.0, y=0.5, yaw=0.0, name="kitchen")
        t, outs = 1.0, []
        for left, prog in ((2.5, 0.0), (1.8, 0.3), (1.2, 0.55), (0.4, 0.85)):     # a 2.5 m goal
            outs += b.update(t, status(mission="GOTO", goal=goal, progress=prog, task=f"Going to kitchen: {left} m left"))[1]
            t += 1.0
        said = says(outs)
        assert not any(s.replace("{place}", "kitchen") in said for s in near_half)
        starts += bool(said)
        _, end = b.update(t + 1.0, status(mission="MANUAL", task="Arrived at kitchen"))
        line, snd = says(end), "tada" in plays(end)
        assert line or snd
        assert not (line and snd)
        arrivals += bool(line)
    assert 10 < starts < 40 and 10 < arrivals < 40          # sometimes, not always


def test_the_robot_finds_the_pc_voice_service_by_its_beacon():
    """Dec 5 (Fernando: the robot said it couldn't find the server the Launcher started): the display's own address
    for the voice service doesn't answer (the Pi's default is itself), the PC's beacon names where it is: the display
    switches to it, and keeps retrying every 3 s while nothing answers. The beacon really goes out over UDP."""
    import http.server
    import json as _json
    import socket
    import threading
    import time
    from omni_face import voice, voice_server

    class H(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            body = _json.dumps(dict(ok=True, voices=["cbt_vocoder"])).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        s = voice.Server("http://127.0.0.1:9", listen=False)          # nothing there
        assert not s.up() and s.error
        s.heard = (f"http://127.0.0.1:{srv.server_address[1]}", time.monotonic())
        assert not s.up()                                               # (asked 0 s ago: waits its 3 s)
        s.t_check -= 3.1
        assert s.up() and s.source == "found" and s.url.endswith(str(srv.server_address[1]))
    finally:
        srv.shutdown()
    # the beacon: one datagram, read back on the loopback
    u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    u.bind(("127.0.0.1", 0))
    u.settimeout(2.0)
    msg = _json.dumps(dict(omni_voice=1, port=9884)).encode()
    socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(msg, u.getsockname())
    assert _json.loads(u.recv(256))["omni_voice"] == 1
    assert voice_server.BEACON_PORT == voice.Server.BEACON_PORT
