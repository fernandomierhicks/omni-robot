"""The robot's sound effects, synthesized (no files to ship or license): short, friendly, and quieter than its voice.

    sound("catch", rate=22050) -> int16 mono samples
Names: hello, catch, miss, launch, whoosh, alert (a fault), warn, beep; the antics (moments.ANTICS): yawn, snore,
giggle, sneeze, hic, babble, aww, woozy, whistle, sigh, boing, sparkle; the voice commands: listen (it heard its
name), heard (a command understood), huh (not understood); scan, tada.
Songs (moments.ANTICS "sing" / "hum" / "dance"), 3-7 s: twinkle, jacques, ode, jingle, hum. All are public-domain
tunes or the robot's own.

Dec 5 (Fernando: the singing and the little sounds "sound like from long ago, with the bad voice"): nothing here
imitates a human voice any more. Everything speaks the robot's own language, the chirps' (below): clean glides with a
little FM sparkle ("chip"), soft round tones ("coo"), and a small bell for the musical ones, in a light room (a short
reverb tail), so a yawn is a sleepy chirp sliding down and a song is the robot whistling it on its chirp voice with a
bell under the strong beats, not a formant "la".
"""

from __future__ import annotations

import numpy as np


def _env(n, rate, attack=0.01, release=0.08):
    e = np.ones(n)
    a, r = (min(max(1, int(x * rate)), max(1, n // 2)) for x in (attack, release))     # short notes: shorter fades
    e[:a] = np.linspace(0, 1, a)
    e[-r:] *= np.linspace(1, 0, r)
    return e


def _phase(f, n, rate, vib=0.0, vib_hz=5.5):
    t = np.arange(n) / rate
    f = np.broadcast_to(np.asarray(f, float), (n,)) if np.ndim(f) else np.full(n, float(f))
    return 2 * np.pi * np.cumsum(f * (1 + vib * np.sin(2 * np.pi * vib_hz * t))) / rate


def _chip(f, dur, rate, vib=0.0, attack=0.006, release=None, spark=0.6):
    """The chirp voice: a glide (f: Hz, or an array: a contour) with a little FM sparkle."""
    n = max(8, int(dur * rate))
    ph = _phase(f, n, rate, vib)
    w = np.sin(ph + spark * np.sin(2.0 * ph)) * 0.8 + 0.2 * np.sin(2 * ph)
    return w * _env(n, rate, attack, release if release is not None else min(0.06, dur * 0.4))


def _coo(f, dur, rate, vib=0.0, attack=0.03, release=None, trem=0.0):
    """The soft round voice: a near-sine with two quiet harmonics; trem: a tremble (worry, sleep)."""
    n = max(8, int(dur * rate))
    t = np.arange(n) / rate
    ff = np.broadcast_to(np.asarray(f, float), (n,)) if np.ndim(f) else np.full(n, float(f))
    if trem:
        ff = ff * (1 + trem * np.sin(2 * np.pi * 9 * t))
    ph = _phase(ff, n, rate, vib)
    w = np.sin(ph) + 0.22 * np.sin(2 * ph) + 0.06 * np.sin(3 * ph)
    return w * _env(n, rate, attack, release if release is not None else min(0.12, dur * 0.45))


def _bell(f, dur, rate, decay=None, bright=2.2):
    """A small bell / glockenspiel: FM with a falling index, an exponential decay, a soft inharmonic partial."""
    n = max(8, int(dur * rate))
    t = np.arange(n) / rate
    d = decay if decay is not None else max(0.12, 0.45 * dur)
    idx = bright * np.exp(-t / (0.35 * d))
    ph = 2 * np.pi * f * t
    w = np.sin(ph + idx * np.sin(3.5 * ph)) + 0.25 * np.sin(2.76 * ph) * np.exp(-t / (0.3 * d))
    e = np.exp(-t / d)
    e[: max(1, int(0.002 * rate))] *= np.linspace(0, 1, max(1, int(0.002 * rate)))
    return w * e


def _sweep(f0, f1, dur, rate, voice="chip"):
    n = max(8, int(dur * rate))
    f = np.geomspace(f0, f1, n)
    return _chip(f, dur, rate) if voice == "chip" else _coo(f, dur, rate)


def _noise(dur, rate, smooth=40, seed=0):
    n = int(dur * rate)
    return np.convolve(np.random.default_rng(seed).normal(0, 1, n), np.ones(smooth) / smooth, "same")


def _cat(*parts, rate=22050):
    """Pieces and rests (a number: seconds of silence), end to end."""
    return np.concatenate([np.zeros(int(p * rate)) if np.isscalar(p) else p for p in parts])


def _over(base, top, at: float, gain: float, rate: int):
    """top mixed into base at `at` s, at `gain` (base keeps its length; top is cut to fit)."""
    out = base.copy()
    k = int(at * rate)
    m = max(0, min(len(top), len(out) - k))
    out[k:k + m] += gain * top[:m]
    return out


def _room(w, rate, wet=0.16, tail=0.28):
    """A light room: a short, dark, decaying noise tail convolved in (a few ms of pre-delay), so the sounds sit in a
    space instead of in a box. Same length plus the tail."""
    n = int(tail * rate)
    if n < 8 or not len(w):
        return w
    t = np.arange(n) / rate
    ir = np.random.default_rng(11).normal(0, 1, n) * np.exp(-t / (tail / 5))
    ir = np.convolve(ir, np.ones(6) / 6, "same")                    # darker: no fizz
    ir[: int(0.006 * rate)] = 0.0
    ir /= np.sqrt(np.sum(ir ** 2)) or 1.0
    m = len(w) + n
    k = 1 << int(np.ceil(np.log2(m)))
    rev = np.fft.irfft(np.fft.rfft(w, k) * np.fft.rfft(ir, k), k)[:m]
    out = np.concatenate([w, np.zeros(n)])
    return out + wet * rev * (np.max(np.abs(w)) / (np.max(np.abs(rev)) or 1.0))


def _normal(w, volume):
    w = w / max(1e-9, float(np.max(np.abs(w)))) * volume
    return (w * 32767).astype(np.int16)


# note frequencies (Hz), equal temperament from A4 = 440
_N = {n: 440.0 * 2 ** ((i - 9) / 12) for i, n in enumerate(("C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"))}


def _hz(name: str) -> float:
    """"C5", "G4", "-" (a rest) -> Hz (0 for a rest)."""
    if name == "-":
        return 0.0
    return _N[name[:-1]] * 2 ** (int(name[-1]) - 4)


def _tune(text: str, beat: float):
    """"C5 C5 G5:2 -" -> [(Hz, s)]: a note per word, ":k" = k beats."""
    out = []
    for w in text.split():
        n, _, k = w.partition(":")
        out.append((_hz(n), beat * (float(k) if k else 1.0)))
    return out


SONG_NOTES = {
    # Twinkle, Twinkle, Little Star (traditional), the first line
    "twinkle": ("C5 C5 G5 G5 A5 A5 G5:2 F5 F5 E5 E5 D5 D5 C5:2", 0.26, "chip"),
    # Frere Jacques (traditional), the first two lines
    "jacques": ("F4 G4 A4 F4 F4 G4 A4 F4 A4 A#4 C5:2 A4 A#4 C5:2", 0.27, "chip"),
    # Ode to Joy (Beethoven), the first phrase
    "ode": ("E5 E5 F5 G5 G5 F5 E5 D5 C5 C5 D5 E5 E5:1.5 D5:0.5 D5:2", 0.25, "chip"),
    # the robot's own jingle
    "jingle": ("G5:0.5 C6:0.5 B5:0.5 G5:0.5 E5 - E5:0.5 F5:0.5 G5:0.5 A5:0.5 G5:2", 0.24, "chip"),
    # a content hum (the soft voice, low), quieter
    "hum": ("E4 G4:0.5 A4:0.5 G4 E4 D4:2 E4 G4:2", 0.3, "coo"),
}
SONGS = tuple(SONG_NOTES)


def song_seconds(name: str) -> float:
    notes, beat, _ = SONG_NOTES[name]
    return sum(d for _, d in _tune(notes, beat))


def _melody(notes, rate, voice="chip", beat=0.25):
    """The robot whistling a tune on its chirp voice: each note a short glide up into its pitch (a little scoop, like
    a chirp), a breath of a gap, a touch of vibrato on the long ones; a bell an octave down under each strong note."""
    out = np.zeros(int(sum(d for _, d in notes) * rate) + int(0.6 * rate))
    pos, prev = 0, None
    for i, (f, d) in enumerate(notes):
        n = int(d * rate)
        if f > 0:
            dur = max(0.05, d - 0.035)
            k = int(dur * rate)
            start = f * (0.94 if prev is None or prev <= 0 else (prev / f) ** 0.35)   # a scoop from the last note
            scoop = int(min(0.045, dur * 0.3) * rate)
            contour = np.full(k, f)
            contour[:scoop] = np.geomspace(start, f, scoop) if scoop > 1 else f
            long = d >= 1.5 * beat
            v = (_chip(contour, dur, rate, vib=0.012 if long else 0.0, attack=0.008, release=min(0.08, dur * 0.35),
                       spark=0.35) if voice == "chip" else
                 _coo(contour, dur, rate, vib=0.01 if long else 0.0, attack=0.04, release=min(0.12, dur * 0.4)))
            out[pos:pos + len(v)] += v
            strong = d >= 2 * beat - 1e-6 or i % 4 == 0
            if voice == "chip" and strong:                  # the bell under it, an octave down, soft
                bl = _bell(f / 2, min(0.9, d + 0.3), rate, decay=0.35 * (d + 0.3), bright=1.4) * 0.35
                out[pos:pos + len(bl)] += bl[: len(out) - pos]
        prev = f if f > 0 else prev
        pos += n
    return out


def song(name: str, rate: int = 22050, volume: float = 0.5) -> np.ndarray:
    notes, beat, voice = SONG_NOTES[name]
    w = _room(_melody(_tune(notes, beat), rate, voice, beat), rate, wet=0.2, tail=0.4)
    n, f = int((song_seconds(name) + 0.15) * rate), int(0.15 * rate)     # its timed length: the tail fades out
    w = w[:n].copy()
    w[-f:] *= np.linspace(1.0, 0.0, f)
    return _normal(w, volume * (0.7 if name == "hum" else 1.0))


def _effect(name: str, rate: int):
    """The sound before the room, or None for an unknown name."""
    c5, e5, g5, c6, e6, g6 = 523.3, 659.3, 784.0, 1046.5, 1318.5, 1568.0
    C = lambda *p: _cat(*p, rate=rate)                                  # noqa: E731
    if name == "hello":                                  # a bell and a bright chirp up: "hi!"
        return C(_bell(g5, 0.12, rate, 0.1) * 0.6, _over(_bell(c6, 0.45, rate), _chip(np.geomspace(c6, e6, int(0.14 * rate)), 0.14, rate), 0.0, 0.5, rate))
    if name == "catch":                                  # a quick arpeggio on the bell, a chirp on top of the last
        return C(*[_bell(f, 0.08, rate, 0.1) * 0.8 for f in (c5, e5, g5)],
                 _over(_bell(c6, 0.55, rate), _chip(np.geomspace(c6, g6, int(0.18 * rate)), 0.18, rate), 0.03, 0.4, rate))
    if name == "tada":                                   # one more in the bin: two bells and a sparkle on top
        return C(_bell(g5, 0.12, rate, 0.1) * 0.8,
                 _over(_bell(c6, 0.55, rate), _chip(np.geomspace(e6, g6, int(0.12 * rate)), 0.12, rate), 0.05, 0.3, rate))
    if name == "miss":                                   # a soft, falling "aw" in two chirps
        return C(_coo(np.geomspace(620, 470, int(0.2 * rate)), 0.2, rate), 0.05,
                 _coo(np.geomspace(470, 300, int(0.4 * rate)), 0.4, rate, trem=0.02))
    if name == "launch":
        return _sweep(260, 1500, 0.35, rate)
    if name == "whoosh":
        n = int(0.4 * rate)
        return _noise(0.4, rate) * _env(n, rate, 0.15, 0.2) * 1.5
    if name == "alert":                                  # a fault: clear and urgent, but round, not a buzzer
        return C(*[x for f in (988, 740, 988, 740) for x in (_chip(f, 0.13, rate, spark=0.2, attack=0.004), 0.035)])
    if name == "warn":
        return C(_chip(784, 0.12, rate, spark=0.2, attack=0.004), 0.045, _chip(622, 0.2, rate, spark=0.2, attack=0.004))
    if name == "yawn":                                   # a sleepy chirp: a little lift, a long slow fall, a sigh
        k1, k2 = int(0.28 * rate), int(0.85 * rate)
        lift = _coo(np.geomspace(480, 620, k1), 0.28, rate, attack=0.12, release=0.02)
        fall = _coo(np.geomspace(620, 230, k2), 0.85, rate, attack=0.01, release=0.4, trem=0.015)
        w = np.concatenate([lift, fall])
        return w + _noise(len(w) / rate + 0.01, rate, 30, 3)[: len(w)] * _env(len(w), rate, 0.4, 0.6) * 0.06
    if name == "snore":                                  # a low, slow coo in, a soft whistle out
        k = int(0.6 * rate)
        inn = _coo(np.geomspace(140, 170, k), 0.6, rate, attack=0.25, release=0.2, trem=0.08) * 0.7
        return C(inn, 0.1, 0.45 * _coo(np.geomspace(900, 640, int(0.4 * rate)), 0.4, rate, attack=0.08, release=0.25))
    if name == "giggle":                                 # "hehehe" in chirps: quick falling blips
        return C(*[x for f in (1500, 1420, 1330, 1240, 1150) for x in
                   (_chip(np.geomspace(f * 1.18, f, int(0.06 * rate)), 0.06, rate, spark=0.5), 0.04)])
    if name == "sneeze":                                 # two rising chirps (ah... ah...), a burst, a drop
        ah = lambda f, d: _coo(np.geomspace(f, f * 1.35, int(d * rate)), d, rate, attack=0.06, release=0.04)  # noqa: E731
        burst = _noise(0.16, rate, 4, 2) * _env(int(0.16 * rate), rate, 0.003, 0.12) * 0.9
        drop = _chip(np.geomspace(1400, 500, int(0.2 * rate)), 0.2, rate)
        return C(ah(520, 0.28), 0.12, ah(600, 0.32), 0.07, burst + 0.6 * drop[: len(burst)], drop[len(burst):] * 0.6)
    if name == "hic":                                    # a hiccup: a tiny jump up, a click
        return C(_chip(np.geomspace(700, 1700, int(0.06 * rate)), 0.06, rate), 0.02, 0.5 * _bell(1700, 0.08, rate, 0.04))
    if name == "babble":                                 # robot chatter: beeps and boops
        rng = np.random.default_rng(7)
        parts = []
        for _ in range(9):
            f0, f1, d = rng.uniform(700, 2200), rng.uniform(700, 2200), rng.uniform(0.04, 0.1)
            parts += [_sweep(f0, f1, d, rate), float(rng.uniform(0.012, 0.05))]
        return C(*parts)
    if name == "aww":                                    # warm and fond: a soft rise and a slow fall
        return C(_coo(np.geomspace(560, 720, int(0.22 * rate)), 0.22, rate, attack=0.06, release=0.02),
                 _coo(np.geomspace(720, 480, int(0.55 * rate)), 0.55, rate, attack=0.01, release=0.3, vib=0.01))
    if name == "woozy":                                  # dizzy: a wobbling slide
        n = int(1.1 * rate)
        t = np.arange(n) / rate
        return _coo(560 * (1 + 0.2 * np.sin(2 * np.pi * 3.0 * t)) * np.geomspace(1.2, 0.7, n), 1.1, rate)
    if name == "whistle":                                # two clean notes, the second sliding down
        return C(_chip(np.geomspace(1400, 2100, int(0.25 * rate)), 0.25, rate, vib=0.008, spark=0.15), 0.06,
                 _chip(np.geomspace(2100, 1300, int(0.5 * rate)), 0.5, rate, vib=0.012, spark=0.15))
    if name == "sigh":                                   # a breath out with a soft falling coo
        n = int(0.9 * rate)
        return (_noise(0.9, rate, 30, 4) * _env(n, rate, 0.2, 0.5) * 0.35
                + _coo(np.geomspace(520, 300, n), 0.9, rate, attack=0.18, release=0.5))
    if name == "boing":
        n = int(0.5 * rate)
        t = np.arange(n) / rate
        return _coo(260 * (1 + 0.5 * np.exp(-t * 6) * np.sin(2 * np.pi * 14 * t)), 0.5, rate, attack=0.004)
    if name == "sparkle":                                # a wink's twinkle: three tiny bells
        return C(_bell(g6, 0.06, rate, 0.05), _bell(2093, 0.06, rate, 0.05), _bell(2637, 0.3, rate, 0.12))
    if name == "listen":                                 # it heard its name: a soft rising pair
        return C(_bell(e5, 0.08, rate, 0.08) * 0.7, _chip(np.geomspace(c6 * 0.95, c6, int(0.12 * rate)), 0.12, rate))
    if name == "heard":                                  # a command understood: up, bright
        return C(_chip(g5, 0.06, rate), 0.012, _chip(c6, 0.06, rate), 0.012, _bell(g6, 0.25, rate, 0.1))
    if name == "huh":                                    # not understood: a questioning chirp
        return C(_chip(700, 0.08, rate), 0.05, _chip(np.geomspace(760, 1300, int(0.24 * rate)), 0.24, rate))
    if name == "scan":                                   # patrol: a radar sweep out and back
        return 0.6 * np.concatenate([_sweep(300, 900, 0.45, rate, "coo"), _sweep(900, 300, 0.45, rate, "coo")])
    if name == "beep":
        return _chip(1000, 0.08, rate, spark=0.2)
    return None


def sound(name: str, rate: int = 22050, volume: float = 0.5) -> np.ndarray:
    if name in SONG_NOTES:
        return song(name, rate, volume)
    w = _effect(name, rate)
    if w is None:
        w = _effect("beep", rate)
    dry = name in ("alert", "warn", "beep", "whoosh")      # the warnings stay crisp
    return _normal(w if dry else _room(w, rate), volume)


NAMES = ("hello", "catch", "miss", "launch", "whoosh", "alert", "warn", "beep", "yawn", "snore", "giggle", "sneeze",
         "hic", "babble", "aww", "woozy", "whistle", "sigh", "boing", "sparkle", "listen", "heard", "huh", "scan", "tada")


# -- chirps: its feelings in its own robot language (expression.REACTIONS; Nov 21) ---------------------------------
# Each emotion is a contour, the way intonation carries feeling without words: a question rises at the end, joy
# bounces up in major steps, sadness slides down slowly, worry trembles, frustration buzzes low, a startle jumps high
# and tumbles. A syllable is (start Hz, end Hz, seconds, timbre, gap after); timbres: "chip" (a clean glide with a
# little FM sparkle), "coo" (a soft vowel-like tone), "buzz" (a rough low square), "trem" (trembling). Each emotion
# has VARIANTS seeded variations (small changes of pitch and timing): played in turn, no two in a row the same.
VARIANTS = 3


def _syll(f0, f1, dur, rate, timbre="chip"):
    n = max(8, int(dur * rate))
    t = np.arange(n) / rate
    f = np.geomspace(max(40.0, f0), max(40.0, f1), n)
    if timbre == "trem":
        f = f * (1 + 0.045 * np.sin(2 * np.pi * 11 * t))
    ph = 2 * np.pi * np.cumsum(f) / rate
    if timbre == "buzz":
        w = 0.55 * np.sign(np.sin(ph)) + 0.45 * np.sin(ph)
        w = np.convolve(w, np.ones(6) / 6, "same")                 # a softer edge
    elif timbre == "coo":
        w = np.sin(ph) + 0.25 * np.sin(2 * ph) + 0.08 * np.sin(3 * ph)
    else:                                                          # chip: a glide with a little FM sparkle
        w = np.sin(ph + 0.6 * np.sin(2.0 * ph)) * 0.8 + 0.2 * np.sin(2 * ph)
    att = 0.006 if timbre in ("chip", "buzz") else 0.03
    return w * _env(n, rate, att, min(0.06, dur * 0.4))


def _contour(emotion: str, rng) -> list:
    """The emotion's syllables, varied a little by rng: [(f0, f1, s, timbre, gap)]."""
    j = lambda x, s=0.06: x * (1 + rng.uniform(-s, s))          # noqa: E731  (a little variation)
    b = j(900.0, 0.08)                                           # its "voice": around 900 Hz
    if emotion == "happy":                                       # bouncy, up in major steps, a skip at the end
        return [(j(b), j(b * 1.26), j(0.07), "chip", 0.03), (j(b * 1.12), j(b * 1.5), j(0.07), "chip", 0.03),
                (j(b * 1.5), j(b * 1.68), j(0.11), "chip", 0.0)]
    if emotion == "excited":                                     # quick and high, a trill climbing up
        k = int(rng.integers(5, 7))
        return [(j(b * (1.1 + 0.12 * i)), j(b * (1.3 + 0.12 * i)), j(0.045), "chip", 0.012) for i in range(k)] + \
            [(j(b * 1.9), j(b * 2.4), j(0.14), "chip", 0.0)]
    if emotion == "proud":                                       # ta-da: up a fifth, then a flourish
        return [(j(b), j(b), j(0.09), "chip", 0.04), (j(b * 1.5), j(b * 1.5), j(0.09), "chip", 0.03),
                (j(b * 2.0), j(b * 1.8), j(0.06), "chip", 0.01), (j(b * 1.8), j(b * 2.0), j(0.2), "coo", 0.0)]
    if emotion == "affection":                                   # warm, low, a slow fall with a lift: "ooo-woo"
        return [(j(b * 0.62), j(b * 0.8), j(0.22), "coo", 0.04), (j(b * 0.8), j(b * 0.58), j(0.38), "coo", 0.0)]
    if emotion == "content":                                     # two soft notes, settling down
        return [(j(b * 0.9), j(b * 0.9), j(0.12), "coo", 0.04), (j(b * 0.75), j(b * 0.72), j(0.2), "coo", 0.0)]
    if emotion == "relieved":                                    # a long fall: "phew"
        return [(j(b * 1.2), j(b * 0.5), j(0.55), "coo", 0.0)]
    if emotion == "curious":                                     # a question: low, then rising at the end
        return [(j(b * 0.8), j(b * 0.78), j(0.1), "chip", 0.05), (j(b * 0.85), j(b * 1.45), j(0.24), "chip", 0.0)]
    if emotion == "surprised":                                   # a quick whoop up
        return [(j(b * 0.7), j(b * 1.9), j(0.16), "chip", 0.02), (j(b * 1.9), j(b * 1.7), j(0.08), "chip", 0.0)]
    if emotion == "startled":                                    # a sharp jump high, then tumbling down
        return [(j(b * 2.2), j(b * 2.6), j(0.05), "chip", 0.02), (j(b * 2.4), j(b * 0.9), j(0.18), "trem", 0.0)]
    if emotion == "focused":                                     # a short, low double blip: "on it"
        return [(j(b * 0.7), j(b * 0.7), j(0.05), "chip", 0.04), (j(b * 0.84), j(b * 0.84), j(0.06), "chip", 0.0)]
    if emotion == "effort":                                      # a low strained buzz, rising
        return [(j(b * 0.25), j(b * 0.36), j(0.45), "buzz", 0.0)]
    if emotion == "worried":                                     # trembling, minor, wavering down
        return [(j(b * 1.0), j(b * 1.19), j(0.16), "trem", 0.05), (j(b * 1.12), j(b * 0.84), j(0.3), "trem", 0.0)]
    if emotion == "frustrated":                                  # two low, harsh buzzes: "bzzt-bzzt"
        return [(j(b * 0.3), j(b * 0.27), j(0.12), "buzz", 0.06), (j(b * 0.3), j(b * 0.24), j(0.18), "buzz", 0.0)]
    if emotion == "sad":                                         # a slow slide down, minor
        return [(j(b * 0.84), j(b * 0.7), j(0.25), "coo", 0.06), (j(b * 0.7), j(b * 0.47), j(0.5), "coo", 0.0)]
    if emotion == "tired":                                       # a yawn: up a little, then a long low fall
        return [(j(b * 0.5), j(b * 0.65), j(0.3), "coo", 0.0), (j(b * 0.65), j(b * 0.35), j(0.6), "coo", 0.0)]
    if emotion == "bored":                                       # flat and low: "meh-meh"
        return [(j(b * 0.55), j(b * 0.55), j(0.18), "coo", 0.08), (j(b * 0.5), j(b * 0.49), j(0.26), "coo", 0.0)]
    return [(b, b, 0.08, "chip", 0.0)]


CHIRP_EMOTIONS = ("happy", "excited", "proud", "affection", "content", "relieved", "curious", "surprised", "startled",
                  "focused", "effort", "worried", "frustrated", "sad", "tired", "bored", "love")


def chirp(emotion: str, rate: int = 22050, volume: float = 0.45, variant: int = 0) -> np.ndarray:
    """A chirp for the emotion ("love" is affection), variant 0..VARIANTS-1: int16 mono."""
    emotion = "affection" if emotion == "love" else emotion
    rng = np.random.default_rng(1000 + 17 * variant + CHIRP_EMOTIONS.index(emotion if emotion in CHIRP_EMOTIONS
                                                                             else "happy"))
    parts = []
    for f0, f1, d, timbre, gap in _contour(emotion, rng):
        parts += [_syll(f0, f1, d, rate, timbre), np.zeros(int(gap * rate))]
    return _normal(np.concatenate(parts), volume)
