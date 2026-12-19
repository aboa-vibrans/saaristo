# Saaristo

> *Between the skerries the evening folds its light,*
> *a sine bent back on itself, once, then five times over.*
> *The gate closes slowly, the way a harbour darkens,*
> *and somewhere a spring still trembles with the last wave,*
> *a lighthouse pulse counting islands no one has named.*

**A West Coast complex-oscillator voice for Akai MPC and Force**

Vibecoded by a random lazy AI Sloperator. Hooray!

A modulation oscillator bends a principal oscillator through FM, AM and timbre modulation. The result goes through a five-corner wavefolder, a vactrol-style low pass gate with drive, a binaural Doppler panner and a spring tank. Around the voice sit a random-voltage source, four attack/decay function generators per voice and a 7-slot modulation matrix. It plays mono or 2–6 voices, with MPE.

Inspired by West Coast complex-oscillator voices, and by ZuikoMedia's Too-Five-Nine ([zuikosuite](https://github.com/scrichton/zuikosuite)). Saaristo is an independent, clean-room implementation of those ideas: all code here is new, and it is not affiliated with ZuikoMedia or anyone else.

## Install

1. Build with the [MPC Plugin SDK](https://github.com/inmusic-software/mpc-plugin-builder-sdk) checked out beside this repository: `python3 ../mpc-plugin-builder-sdk/tools/build.py .`
2. Copy `build/Aboa Vibrans - VST - Saaristo/` into a folder named `VST2 Plugins` at the root of a USB drive or SD card.
3. The MPC/Force must run **MPC OS 3.10.1 or later**. Turn on **Preferences → Enhancements (Beta) → Enable Enhancements** and **External Plugin Support**.
4. Load it as a plugin instrument on a track. Third-party plugins can crash the MPC, so save often.

## The screen and the Q-Links

Six pages, one per function key. **Each column of four controls on a page is one module.** The MPC banks the Q-Links by column:

- **MPC Live / Live II / Force:** touching any control brings that module's four controls under the knobs, top to bottom.
- **16-knob MPCs (X, One, Key):** the knob next to a control edits it.

| Page | Column 1 | Column 2 | Column 3 | Column 4 |
|---|---|---|---|---|
| **VOICE** | **Mod Osc:** Mod Freq, Mod Range, Mod Wave, Mod Keys | **Bus:** FM Index, AM Index, Timbre Mod, Phase Lock | **Principal Osc:** Pitch, Fine, Glide, Glide Mode | **Folder:** Timbre, Symmetry, Order, Fold LPF |
| **GATE** | **Low pass gate:** Decay, Colour, Velocity, Response | **Mixer:** In1 Source, In1 Level, In2 Source, In2 Level | **Output:** Drive, Room, Spread, Level | **Spring:** Spring Mix, Spring Len, Spring Tone, Spring HPF |
| **ENV** | **Env A:** Atk, Dec, Mode, Trig | **Env B** | **Env C** | **Env D** |
| **MOTION** | **Random:** Fluct1 Rate, Fluct2 Rate, Slew, Dist | **Pulse:** Pulse Src, Pulse Rate, Pulse Div, States N | **Head:** Orbit, Orbit Rate, Pan X, Pan Y | **Play:** Voices, Priority, Vintage, Bend Range |
| **MOD 1-4** | **Slot 1:** Source, Dest, Depth, Via | Slot 2 | Slot 3 | Slot 4 |
| **MOD 5-7** | Slot 5 | Slot 6 | Slot 7 | **Setup:** Quality, MPE, Key Follow, Wheel>Timbre |

In **Program/Track Q-Link mode** (knobs banked to the program instead of the screen), the 16 knobs hold the parameters you reach for most, as four sets of four:

| Q-Links | Set |
|---|---|
| 1–4 | Level, Decay, Colour, Drive (gate and output) |
| 5–8 | Timbre, Symmetry, Order, Timbre Mod (folder) |
| 9–12 | Mod Freq, FM Index, AM Index, Glide (modulation) |
| 13–16 | Spring Mix, Spring Len, Orbit, Orbit Rate (space) |

The layout lives in `tools/make_ui.py`, written column by column. Regenerate it with `python3 tools/make_ui.py > ui.json`.

## Signal flow (per voice)

Mod Osc → FM / AM / Timbre Mod / Phase Lock → Principal Osc → Folder ⇄ Shaper (Order) → Fold LPF → input mixer → low pass gate → Drive → (decimated when Quality is 2x) → Head panner → voice mix → shared spring tank → Level → out.

## Modules

- **Mod Osc:** saw, square or triangle (band-limited saw and square).
  - Range High: 32 Hz–8.2 kHz.
  - Range Low: 0.2–80 Hz, which makes it a shapeable LFO.
  - Mod Keys makes it follow the keyboard (relative to C4).
- **Bus:**
  - **FM Index:** linear, through-zero FM of the principal oscillator, up to 4× deviation.
  - **AM Index:** blends the dry signal against full AM.
  - **Timbre Mod:** modulates the fold depth at audio rate.
  - **Phase Lock:** hard sync to the Mod Osc. It is sub-sample accurate, so set the Mod Osc *below* the principal oscillator.
- **Principal Osc:** sine core, with square, triangle and spike outputs for the mixer.
  - Pitch ±36 st, Fine ±100 ct, Glide up to 2 s.
  - **Glide Mode:**
    - **Linear:** fixed time per glide.
    - **Exp:** RC-style glide.
    - **Auto:** mono glides only on legato notes; poly glides each voice from its own last note.
- **Folder:** a parallel-cell triangle folder with five corners each side. Every corner is band-limited with a 2-point polyBLAMP: at 1x it cuts aliasing by about 15 dB compared with a plain folder.
  - **Symmetry:** a DC offset ahead of the folder.
  - **Order:** crossfades to a phase-distortion shaper that Timbre sweeps from sine to saw. Symmetry morphs the shaper towards an "M".
  - **Fold LPF:** a gentle one-pole at 2 kHz.
- **Mixer:**
  - **In1:** Final, Sine, Square, Triangle, Mod Osc or Spike.
  - **In2:** None, Mod Osc, white/pink/blue noise, or four switching-style ring modulations (Sine or Fold × Mod Osc sine or square), with a little carrier leak.
  - **Levels:** Off to +6 dB, with 0 dB at the centre.
- **Low pass gate:** a vactrol model that darkens as it closes and ends in a slow tail. High notes fade faster.
  - **Response:**
    - **VCA:** plain gated VCA.
    - **Ping:** every note strikes the gate.
    - **Gate:** open while held.
    - **Env:** the matrix's *LPG Level* opens it; patch an envelope there.
    - **Env VCA:** as Env, but a clean VCA, so the tone stays bright as it fades.
  - **Colour:** how much it filters as it fades.
  - **Velocity:** how much key velocity strikes it.
  - **Drive:** 0–26 dB soft saturation with make-up gain.
- **Head:** each voice sits at a point in front of two ears.
  - Per-ear delay, distance gain, head-shadow lowpass and one early reflection. Movement gives real Doppler.
  - **Orbit:** circles the source; each voice starts at a different phase.
  - **Room:** Off (plain equal-power pan), Tiny, Small, Medium or Huge.
  - **Spread:** fans the voices from left to right.
- **Spring:** four dispersive "springs" (delay loops with stretched allpass chains, which give the falling chirp) on a mono send.
  - **HPF:** 12 dB/oct, 20 Hz–1 kHz.
  - **Tone:** high cut, 800 Hz–12.8 kHz.
  - **Length:** feedback.
  - **Mix:** equal power.
  - The tank runs at half rate and sleeps when silent.
- **Random** (shared by all voices, updated at about 2.7 kHz):
  - White, Pink and Blue noise.
  - Fluct 1 and 2: smooth random voltages.
  - Quant N+1 (bell-shaped) and Quant 2N (uniform) steps.
  - Stored (256 states) and Stored Dist (Dist: left favours low, middle is a bell, right favours high).
  - Integrator: Stored Dist through Slew.
  - **Pulse:** 5 ms. It comes from Clock (Pulse Rate), Keys (every note-on) or Sync (Pulse Div against the MPC tempo, locked to the song position while playing).
- **Env A–D** (per voice): linear attack/decay, 1 ms–10 s.
  - **Mode:**
    - **Transient:** full rise and fall on each trigger.
    - **Sustained:** holds while the gate is high.
    - **Cyclic:** loops; free-running when Trig is Off.
  - **Trig:**
    - **Off.**
    - **Gate:** held keys; every note retriggers.
    - **Pulse.**
    - **Chain:** fires when the previous generator finishes its attack (A←D, B←A, C←B, D←C), which gives quadrature pairs.
    - **Tempo divisions** 1/1–1/32, 1/4T, 1/8T, 1/16T and 1/8D. The gate is high for the first half of each division.
  - Quad A+B and Quad C+D are matrix sources.
- **Matrix (7 slots):** **Source × Depth (±100%) × Via → Dest.**
  - **Sources:** the random outputs, Pulse, Env A–D, Velocity, Aftertouch (channel, poly or MPE pressure, whichever is higher), Quad A+B, Quad C+D, Slide (CC74 or MPE slide), Note Pitch (C4 = 0, ±5 octaves = ±1), Mod Wheel and Mod Osc. **Via** takes the same list; "None" means 1.
  - **Destinations:** Mod Freq, FM Index, AM Index, Timbre, Pitch, Symmetry, Order, LPG Strike, LPG Decay, LPG Level, Pan X, Pan Y, Colour and Drive.
  - **At full depth:**

    | Destination | Range |
    |---|---|
    | Pitch | ±1 octave |
    | Mod Freq | ±4 octaves |
    | Symmetry | its whole range |
    | LPG Decay | ±3 octaves of time |
    | LPG Level and Pan X | ±1 |
    | Drive | ±13 dB |
    | everything else | half its knob range |
  - **LPG Strike:** strikes the gate whenever the routed signal rises past 0.25. *Pulse → LPG Strike* plays the instrument with no keys held, rotating through the voices.
- **Play:**
  - **Voices:** Mono, or 2–6.
  - **Priority** (mono): Low, High or Last; a losing key is remembered.
  - **Vintage:** per-note offsets of pitch, Mod Osc, Timbre and Symmetry, plus slow drift and flutter. The first half of the knob stays subtle.
  - **Bend Range:** 0–24 st.
- **Setup:**
  - **Quality:** 1x or 2x oversampling of the voice core.
  - **MPE:** per-channel bend (±48 st), pressure and slide. MIDI channels 1 and 16 are master channels.
  - **Key Follow:** 1, microtonal 7/8–1/8, macrotonal 5/4–2, fixed (0), inverted (−1, −1/2, −1/4), or stretched octaves (s1, s2).
  - **Wheel>Timbre:** how far the mod wheel opens the folder.
- The sustain pedal (CC64) works.

## Programs

Init, Skerry Pluck, Harbour Bell, Rain Machine (plays itself from the pulse), Lighthouse Pad, Mono Wobble Lead, Ring Metal, Sync Bass.

The MPC applies every parameter of a program, so loading one also sets Quality, MPE, Key Follow and Bend Range to their defaults.

## CPU

Measured on one core of a 2012 desktop CPU (i7-3770). The MPC is several times slower.

| Configuration | CPU |
|---|---|
| Idle, spring asleep | 0.2% |
| Spring tank, while it rings | +0.23% |
| Each sounding voice at 1x | about 0.24% |
| Each sounding voice at 2x | about 0.45% |
| 6 voices at 2x, all sounding | about 3.5% |

**Quality defaults to 1x on 32-bit MPCs and Force** (X, Live, Live II, One, Key 61/37, Force) and to 2x on 64-bit ones (Live III, XL). On a 32-bit MPC, start with 4 voices and raise them while watching the MPC's CPU meter. Released voices stop costing CPU 0.3 s after they fall silent.

## Not implemented (compared with Too-Five-Nine's feature list)

- Scala `.scl`/`.kbm` tuning files: there is no file browser for plugins. Key Follow is implemented.
- Sampled oscillator wavetables and convolution spring impulse responses: Saaristo uses mathematical waves and an algorithmic spring instead.
- MIDI learn, the dice, preset saving, the OLED display and multicore rendering. On the MPC, use its own Q-Link assignment, programs and project save.
- 4x/8x oversampling (CPU).
- A full pin matrix: 7 slots fit the screen and the Q-Links.
- The MSFG Host sequencer can't be an MPC plugin: plugins can't host other plugins or send MIDI to the MPC.

## Files

- `src/Saaristo.cpp`: parameters, voices, modulation, MIDI/MPE, programs.
- `src/SaaristoDSP.h`: the folder, gate filter, decimator, head panner and spring tank.
- `ui.json`: generated by `tools/make_ui.py`.

## Ideas, passed on

Saaristo started from ideas, not code: the zuikosuite repository shares its manuals and screenshots but no sources, so everything here was written from the descriptions. In the same spirit, take whatever is useful from Saaristo, whether the folder, the gate, the panner, the column-per-module Q-Link layout or just the mood, and make something new of it. If you do, a line pointing back here is welcome.

## Licence

MIT (see `LICENSE`). Built with the MPC Plugin SDK (MIT).
