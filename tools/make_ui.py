#!/usr/bin/env python3
"""Generate ui.json for Saaristo.

Every page is described as four COLUMNS of four controls. The MPC banks the
Q-Links by column (the SDK's skins use Bank Direction "Column"), so a column
is exactly one bank of four knobs on an MPC Live / Force and one column of
knobs on a 16-knob MPC. Keep each column one module.

ui.json lists controls in reading order (row by row), so this script
transposes the columns. Run it after changing the layout:
    python3 tools/make_ui.py > ui.json
"""
import json

K = lambda n, **kw: dict(param=n, widget="knob", **kw)
B = lambda n: dict(param=n, widget="knob", polarity="bipolar")
F = lambda n: dict(param=n, widget="fader", polarity="unipolar")
S = lambda n: dict(param=n, widget="switch")
M = lambda n: dict(param=n, widget="slider", overlay="menu")
E = None

PAGES = [
    ("VOICE", [
        [K("Mod Freq"), S("Mod Range"), S("Mod Wave"), S("Mod Keys")],          # modulation oscillator
        [K("FM Index"), K("AM Index"), K("Timbre Mod"), S("Phase Lock")],       # the bus
        [B("Pitch"), B("Fine"), K("Glide"), S("Glide Mode")],                   # principal oscillator
        [K("Timbre"), B("Symmetry"), K("Order"), S("Fold LPF")],                # folder
    ]),
    ("GATE", [
        [K("Decay"), K("Colour"), K("Velocity"), M("Response")],                # low pass gate
        [M("In1 Source"), F("In1 Level"), M("In2 Source"), F("In2 Level")],     # input mixer
        [K("Drive"), M("Room"), K("Spread"), F("Level")],                       # voice output
        [F("Spring Mix"), K("Spring Len"), K("Spring Tone"), K("Spring HPF")],  # spring tank
    ]),
    ("ENV", [
        [F("Env %s Atk" % e), F("Env %s Dec" % e), S("Env %s Mode" % e), M("Env %s Trig" % e)]
        for e in "ABCD"
    ]),
    ("MOTION", [
        [K("Fluct1 Rate"), K("Fluct2 Rate"), K("Slew"), B("Dist")],             # smooth random
        [S("Pulse Src"), K("Pulse Rate"), M("Pulse Div"), K("States N")],       # pulse + stepped random
        [K("Orbit"), K("Orbit Rate"), B("Pan X"), K("Pan Y")],                  # binaural head
        [M("Voices"), S("Priority"), K("Vintage"), K("Bend Range")],            # performance
    ]),
    ("MOD 1-4", [[M("M%d Source" % k), M("M%d Dest" % k), B("M%d Depth" % k), M("M%d Via" % k)] for k in (1, 2, 3, 4)]),
    ("MOD 5-7", [[M("M%d Source" % k), M("M%d Dest" % k), B("M%d Depth" % k), M("M%d Via" % k)] for k in (5, 6, 7)]
                + [[S("Quality"), S("MPE"), M("Key Follow"), K("Wheel>Timbre")]]),   # setup
]


def page(name, cols):
    assert len(cols) == 4 and all(len(c) == 4 for c in cols), name
    controls = []
    for row in range(4):
        for col in range(4):
            c = cols[col][row]
            controls.append(c if c is not None else "empty")
    while controls and controls[-1] == "empty":
        controls.pop()
    return {"name": name, "controls": controls}


ui = {"kit": {"theme": "amber"}, "pages": [page(n, c) for n, c in PAGES]}
print(json.dumps(ui, indent=1))
