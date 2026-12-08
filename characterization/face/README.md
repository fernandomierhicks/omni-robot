# Face concepts (Dec 2026)

This folder collects the concepts for a new look for Omni's face screen. **Concept 7 (the LED matrix) was chosen on Dec 6 and is built** in `ros/src/omni_face/omni_face/display.py` (`FaceView(style="led")`, the default; `--style classic` or `OMNI_FACE_STYLE=classic` keeps the smooth eyes). The other concepts stay here for reference.

Open `index.html` in a browser. Each tab is one review round, and a round is a self-contained page:

| File | Round | What |
| --- | --- | --- |
| `round1.html` | 1, concepts 0-10 | Today's face plus 10 styles, animated live: instrument, cute, minimal, cartoon, single lens, floating pair, LED matrix, oscilloscope, calm dots, mechanical iris |
| `round2.html` | 2, concepts 11-20 | 10 further-out styles, animated: constellation, low-poly, jelly blob, particle swarm, brass gauges, kaomoji, ink brush, neon, wireframe globe, NeoPixel rings |
| `round3.html` | 3, concepts 21-70 | 50 static happy/sad sketches in six families, with the findings of the "157 robot faces" study (Kalegina et al., HRI 2018) and links to real robot faces |
| `round4.html` | 4, concepts 71-100 | 30 static concepts that are not two eyes and a mouth: film-machine moods (evoked, not copied), signals, organic forms, mechanisms |

- **Animated rounds (1 and 2).** They run the same animation engine as `display.py`'s `FaceView`: the springs, breathing, blinks, saccades and antic timings, ported to JavaScript. They take the same `FaceState` inputs: moods, antics, gaze, speech level, personas and overlays.
- **Ratings.** Stars and notes stay in the browser's localStorage. **All my picks** in `index.html` collects them from every round as text to paste back.
- **Feedback so far.** Fernando liked 7 (the LED matrix) and found 14 (the particle swarm) interesting. He wants options that are less humanized (round 4).
- **Building the chosen face (done for 7).** Keep the `FaceState` inputs, replace the drawing in `display.py`, and run `ros/src/omni_face/test`.

Published copies, private to the owner:
- All rounds together: https://claude.ai/artifact/AmyrFsBVaEYj1YS4Qnukyc
- Round 1: https://claude.ai/artifact/EiX4YUhngpqjF1CQVzqLFi
- Round 2: https://claude.ai/artifact/Dm4f2jgKmM5zUqSidrzBMv
- Round 3: https://claude.ai/artifact/WwvWLt2PPwZoQ14gipUAwi
- Round 4: https://claude.ai/artifact/Dcnj7HCEpWAnioekrcahwk
