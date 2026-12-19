// Saaristo - a West Coast complex-oscillator voice for MPC and Force, by Aboa Vibrans.
//
// SPDX-License-Identifier: MIT
//
// A clean-room instrument inspired by West Coast complex-oscillator voices and by
// ZuikoMedia's Too-Five-Nine (https://github.com/scrichton/zuikosuite), written
// from published descriptions only. All code is new. See README.md.
//
// SIGNAL FLOW (per voice, Mono or 2-6 voices, rendered at 1x or 2x):
//
//   Mod Osc (saw/square/tri, High or Low range, key tracking)
//      |  FM (linear, through zero) / AM / Timbre Mod / Phase Lock
//      v
//   Principal Osc (sine core + square, triangle and spike outputs)
//      v
//   Folder (5-corner triangle folder, polyBLAMP) <-Order-> Shaper (phase-distortion saw / "M")
//      v                                  + Fold LPF (one pole)
//   Input mixer: In 1 (Final / Sine / Square / Triangle / Mod Osc / Spike)
//              + In 2 (None / Mod Osc / White / Pink / Blue / 4 ring modulations)
//      v
//   Low pass gate (vactrol model: VCA / Ping / Gate / Env / Env VCA) -> Drive (0..26 dB)
//      v  (decimated to 44.1 kHz when Quality = 2x)
//   Head: binaural Doppler panner (orbit, X, Y, room)  -> stereo voice mix
//      v
//   Spring tank (shared, mono send, 12 dB/oct HPF, tone, length) -> Level -> out
//
// MODULATION: a shared random source (noise, two smooth fluctuations, stepped and
// stored random voltages, a slewed integrator and a pulse clock), four per-voice
// attack/decay function generators (Env A-D) and a 7-slot matrix
// (Source x Depth x Via -> Destination). Control rate is 44100 / 16 = 2756 Hz.
//
// PAGES AND Q-LINKS: every page is laid out so that each COLUMN of the 4x4 grid
// is one module. The SDK's skins bank the Q-Links by column, so on an MPC Live
// or Force touching any control brings that module's four controls under the
// knobs; on 16-knob MPCs the knob next to a control edits it.

#include "mpc_plugin.h"
#include "dsp/math.h"
#include "dsp/onepole.h"
#include "dsp/smoother.h"
#include "SaaristoDSP.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace sa;

namespace {

// ---------------------------------------------------------------------------
// Parameters. ORDER AND ids ARE PERMANENT once projects exist: append only.
// The first 16 are the Program-mode Q-Links, as four sets of four:
//   gate/output | folder | modulation oscillator | space.
// ---------------------------------------------------------------------------
enum P
{
    kLevel = 0, kLpgDecay, kColour, kDrive,          // Q-Link set 1: gate + output
    kTimbre, kSymmetry, kOrder, kTimbreMod,          // set 2: folder
    kModFreq, kFm, kAm, kGlide,                      // set 3: mod osc + bus
    kSprMix, kSprLen, kOrbit, kOrbitRate,            // set 4: space
    kModRange, kModWave, kModKeys, kPhaseLock,
    kPitch, kFine, kGlideMode, kFoldLpf,
    kLpgVel, kResponse, kIn1Src, kIn1Lvl, kIn2Src, kIn2Lvl,
    kPanX, kPanY, kRoom, kSpread, kSprHpf, kSprTone,
    kEnvBase,                                        // 4 x {Attack, Decay, Mode, Trigger}
    kFluct1 = kEnvBase + 16, kFluct2, kSlew, kDist,
    kPulseSrc, kPulseRate, kPulseDiv, kStates,
    kVoices, kPriority, kVintage, kBend,
    kKeyFollow, kMpe, kQuality, kWheel,
    kModBase,                                        // 7 x {Source, Dest, Depth, Via}
    kNumParams = kModBase + 28
};
constexpr int kEnvAtk = 0, kEnvDec = 1, kEnvMode = 2, kEnvTrig = 3;
constexpr int kSlotSrc = 0, kSlotDst = 1, kSlotAmt = 2, kSlotVia = 3;
constexpr int kNumSlots = 7;

// Modulation sources (also the Via list, where "Off" reads as "None" = 1).
enum Src
{
    sOff, sWhite, sPink, sBlue, sFluct1, sFluct2, sQuantN1, sQuant2N, sStored, sStoredDist,
    sIntegrator, sPulse, sEnvA, sEnvB, sEnvC, sEnvD, sVelocity, sAftertouch, sQuadAB, sQuadCD,
    sSlide, sNotePitch, sModWheel, sModOsc, kNumSrc
};
const char* const kSrcNames[kNumSrc] = {
    "Off", "White", "Pink", "Blue", "Fluct 1", "Fluct 2", "Quant N+1", "Quant 2N", "Stored", "Stored Dist",
    "Integrator", "Pulse", "Env A", "Env B", "Env C", "Env D", "Velocity", "Aftertouch", "Quad A+B", "Quad C+D",
    "Slide", "Note Pitch", "Mod Wheel", "Mod Osc"};

enum Dst
{
    dOff, dModFreq, dFm, dAm, dTimbre, dPitch, dSymmetry, dOrder, dStrike, dLpgDecay, dLpgLevel,
    dPanX, dPanY, dColour, dDrive, kNumDst
};
const char* const kDstNames[kNumDst] = {
    "Off", "Mod Freq", "FM Index", "AM Index", "Timbre", "Pitch", "Symmetry", "Order", "LPG Strike",
    "LPG Decay", "LPG Level", "Pan X", "Pan Y", "Colour", "Drive"};

// Tempo divisions used by the pulse and the envelopes (in quarter notes).
constexpr int kNumDivs = 10;
const char* const kDivNames[kNumDivs] = {"1/1", "1/2", "1/4", "1/8", "1/16", "1/32", "1/4T", "1/8T", "1/16T", "1/8D"};
const float kDivBeats[kNumDivs] = {4.0f, 2.0f, 1.0f, 0.5f, 0.25f, 0.125f, 2.0f / 3.0f, 1.0f / 3.0f, 1.0f / 6.0f, 0.75f};

enum Trig { tOff, tGate, tPulse, tChain, tSyncFirst };   // tSyncFirst + division index
enum EnvMode { eTransient, eSustained, eCyclic };
enum Response { rVca, rPing, rGate, rEnv, rEnvVca };
enum In1 { i1Final, i1Sine, i1Square, i1Tri, i1ModOsc, i1Spike };
enum In2 { i2None, i2ModOsc, i2White, i2Pink, i2Blue, i2SinWob, i2SinWsq, i2FoldWob, i2FoldWsq };
enum GlideMode { gLinear, gExp, gAuto };
enum Priority { pLow, pHigh, pLast };
enum PulseSrc { psClock, psKeys, psSync };

constexpr int kKeyFollowCount = 17;
const char* const kKeyFollowNames[kKeyFollowCount] = {
    "1", "7/8", "3/4", "5/8", "1/2", "3/8", "1/4", "1/8", "5/4", "3/2", "2", "0", "-1", "-1/2", "-1/4", "s1", "s2"};
const float kKeyFollowFactor[kKeyFollowCount] = {
    1.0f, 0.875f, 0.75f, 0.625f, 0.5f, 0.375f, 0.25f, 0.125f, 1.25f, 1.5f, 2.0f, 0.0f, -1.0f, -0.5f, -0.25f,
    1201.0f / 1200.0f, 1205.0f / 1200.0f};

const float kRoomScale[5] = {0.0f, 0.6f, 1.5f, 3.5f, 8.0f};   // metres: Off, Tiny, Small, Medium, Huge

constexpr int kMaxVoices = 6;
#if defined(__arm__)
constexpr int kDefaultQuality = 0;    // 32-bit ARM: MPC X, Live, Live II, One, Key, Force
#else
constexpr int kDefaultQuality = 1;    // 64-bit ARM (Live III, XL) and desktop test builds
#endif
constexpr int kCtl = 16;              // samples per control tick
constexpr int kMaxOs = 2;

std::vector<std::string> names(const char* const* list, int n)
{
    std::vector<std::string> v;
    for (int i = 0; i < n; ++i) v.push_back(list[i]);
    return v;
}

inline float exp2f_(float x) { return fastExp2(x); }

// ---------------------------------------------------------------------------
// One attack/decay function generator (a "lob"), ticked at control rate.
// ---------------------------------------------------------------------------
struct FuncGen
{
    enum Stage { Idle, Attack, Hold, Decay };
    float level = 0.0f;
    Stage stage = Idle;
    bool prevGate = false;
    bool attackDone = false;        // true on the tick the attack completed (for Chain)
    void reset() { level = 0.0f; stage = Idle; prevGate = false; attackDone = false; }
    void tick(int mode, bool trigger, bool gate, float atkInc, float decInc, bool freeRun)
    {
        attackDone = false;
        if (trigger) stage = Attack;                       // retrigger: rise from the current level
        if (mode == eCyclic && stage == Idle && freeRun) stage = Attack;
        switch (stage)
        {
            case Attack:
                level += atkInc;
                if (level >= 1.0f)
                {
                    level = 1.0f; attackDone = true;
                    stage = (mode == eSustained && gate) ? Hold : Decay;
                }
                else if (mode == eSustained && !gate && !trigger) stage = Decay;
                break;
            case Hold:
                if (!gate) stage = Decay;
                break;
            case Decay:
                level -= decInc;
                if (level <= 0.0f)
                {
                    level = 0.0f;
                    stage = (mode == eCyclic) ? Attack : Idle;
                }
                break;
            case Idle: default: break;
        }
        prevGate = gate;
    }
};

// ---------------------------------------------------------------------------
// One voice
// ---------------------------------------------------------------------------
struct Voice
{
    // identity / allocation
    bool active = false, gate = false, sustained = false, everPlayed = false;
    int key = -1, channel = 0;
    uint32_t age = 0;
    float vel = 0.8f, polyAt = 0.0f;
    int index = 0;

    // pitch
    float pitchNow = 60.0f, pitchTarget = 60.0f, glideInc = 0.0f;
    bool gliding = false;

    // vintage
    float vPitch = 0, vWob = 0, vTim = 0, vSym = 0, drift = 0, driftTarget = 0, flutter = 0;
    int driftTimer = 0;

    // oscillators
    float wPhase = 0.0f, pPhase = 0.0f, wInc = 0.0f, pInc = 0.0f;
    TriFolder folder;
    float foldLp = 0.0f;
    Rng rng;
    ColouredNoise noise;
    float wobbleCtl = 0.0f;         // mod osc value at the last tick (matrix source)

    // per-tick settings
    float fm = 0, am = 0, timbre = 0, tmod = 0, symOff = 0, sym = 0, order = 0, drvGain = 1, drvMakeup = 1;
    bool drive = false, filterOn = true;

    // gate
    float vac = 0.0f;               // vactrol "light" level
    float atkTarget = 0.0f;
    int atkTicks = 0;
    float gain = 0.0f, gainInc = 0.0f;
    Svf2 svf;
    bool strikePending = false;
    float strikeAmt = 0.0f;

    // output
    Halfband2x dec;
    mpc::dsp::DCBlocker dc;
    HeadPanner head;
    float orbitPhase = 0.0f;
    int silentTicks = 0;

    FuncGen env[4];
};

} // namespace

class Saaristo : public mpc::Plugin
{
public:
    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo i;
        i.name = "Saaristo";
        i.vendor = "Aboa Vibrans";
        i.uniqueId = MPC_FOURCC('A', 'j', 's', 'h');   // must match "uid" in plugin.json
        i.version = 1000;
        i.isInstrument = true;
        i.numInputs = 0;
        i.numOutputs = 2;
        return i;
    }

    Saaristo() : mpc::Plugin(makeInfo())
    {
        using namespace mpc;
        const std::vector<std::string> srcNames = names(kSrcNames, kNumSrc);
        std::vector<std::string> viaNames = srcNames; viaNames[0] = "None";
        const std::vector<std::string> dstNames = names(kDstNames, kNumDst);
        std::vector<std::string> trigNames = {"Off", "Gate", "Pulse", "Chain"};
        for (int d = 0; d < kNumDivs; ++d) trigNames.push_back(kDivNames[d]);

        // --- Q-Link set 1: gate + output ---
        addParam(floatParam("level", "Level", -48.0f, 6.0f, -6.0f, "dB", 1));
        addParam(logParam("lpgdecay", "Decay", 30.0f, 6000.0f, 420.0f, "ms", 0));
        addParam(floatParam("colour", "Colour", 0.0f, 100.0f, 50.0f, "%", 0));
        addParam(floatParam("drive", "Drive", 0.0f, 26.0f, 0.0f, "dB", 1));
        // --- set 2: folder ---
        addParam(floatParam("timbre", "Timbre", 0.0f, 100.0f, 20.0f, "%", 0));
        addParam(floatParam("symmetry", "Symmetry", -100.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("order", "Order", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("timbremod", "Timbre Mod", 0.0f, 100.0f, 0.0f, "%", 0));
        // --- set 3: mod osc + bus ---
        addParam(floatParam("modfreq", "Mod Freq", 0.0f, 1.0f, 0.5f, "", 3));
        addParam(floatParam("fm", "FM Index", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("am", "AM Index", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("glide", "Glide", 0.0f, 2000.0f, 0.0f, "ms", 0, 0.4f));
        // --- set 4: space ---
        addParam(floatParam("sprmix", "Spring Mix", 0.0f, 100.0f, 15.0f, "%", 0));
        addParam(floatParam("sprlen", "Spring Len", 0.0f, 100.0f, 60.0f, "%", 0));
        addParam(floatParam("orbit", "Orbit", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(logParam("orbitrate", "Orbit Rate", 0.01f, 50.0f, 0.3f, "Hz", 2));
        // --- mod osc / bus / principal / folder switches ---
        addParam(choiceParam("modrange", "Mod Range", {"Low", "High"}, 1));
        addParam(choiceParam("modwave", "Mod Wave", {"Saw", "Square", "Tri"}, 2));
        addParam(boolParam("modkeys", "Mod Keys", true));
        addParam(boolParam("phaselock", "Phase Lock", false));
        addParam(intParam("pitch", "Pitch", -36, 36, 0, "st"));
        addParam(floatParam("fine", "Fine", -100.0f, 100.0f, 0.0f, "ct", 0));
        addParam(choiceParam("glidemode", "Glide Mode", {"Linear", "Exp", "Auto"}, gAuto));
        addParam(boolParam("foldlpf", "Fold LPF", true));
        // --- gate + mixer ---
        addParam(floatParam("lpgvel", "Velocity", 0.0f, 100.0f, 50.0f, "%", 0));
        addParam(choiceParam("response", "Response", {"VCA", "Ping", "Gate", "Env", "Env VCA"}, rPing));
        addParam(choiceParam("in1src", "In1 Source", {"Final", "Sine", "Square", "Triangle", "Mod Osc", "Spike"}, i1Final));
        addParam(floatParam("in1lvl", "In1 Level", 0.0f, 2.0f, 1.0f, "", 2));
        addParam(choiceParam("in2src", "In2 Source",
                             {"None", "Mod Osc", "White", "Pink", "Blue", "Sin*Mod", "Sin*MSq", "Fold*Mod", "Fold*MSq"}, i2None));
        addParam(floatParam("in2lvl", "In2 Level", 0.0f, 2.0f, 1.0f, "", 2));
        // --- head + output + spring ---
        addParam(floatParam("panx", "Pan X", -100.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("pany", "Pan Y", 0.0f, 100.0f, 20.0f, "%", 0));
        addParam(choiceParam("room", "Room", {"Off", "Tiny", "Small", "Medium", "Huge"}, 1));
        addParam(floatParam("spread", "Spread", 0.0f, 100.0f, 50.0f, "%", 0));
        addParam(logParam("sprhpf", "Spring HPF", 20.0f, 1000.0f, 150.0f, "Hz", 0));
        addParam(floatParam("sprtone", "Spring Tone", 0.0f, 100.0f, 60.0f, "%", 0));
        // --- Env A-D ---
        const char* envLetter[4] = {"A", "B", "C", "D"};
        const int defMode[4] = {eTransient, eSustained, eCyclic, eTransient};
        const int defTrig[4] = {tGate, tGate, tOff, tPulse};
        const float defAtk[4] = {5.0f, 300.0f, 800.0f, 2.0f};
        const float defDec[4] = {400.0f, 900.0f, 1200.0f, 150.0f};
        for (int e = 0; e < 4; ++e)
        {
            char id[32], nm[32];
            std::snprintf(id, sizeof id, "env%satk", envLetter[e]); std::snprintf(nm, sizeof nm, "Env %s Atk", envLetter[e]);
            addParam(logParam(id, nm, 1.0f, 10000.0f, defAtk[e], "ms", 0));
            std::snprintf(id, sizeof id, "env%sdec", envLetter[e]); std::snprintf(nm, sizeof nm, "Env %s Dec", envLetter[e]);
            addParam(logParam(id, nm, 1.0f, 10000.0f, defDec[e], "ms", 0));
            std::snprintf(id, sizeof id, "env%smode", envLetter[e]); std::snprintf(nm, sizeof nm, "Env %s Mode", envLetter[e]);
            addParam(choiceParam(id, nm, {"Transient", "Sustained", "Cyclic"}, defMode[e]));
            std::snprintf(id, sizeof id, "env%strig", envLetter[e]); std::snprintf(nm, sizeof nm, "Env %s Trig", envLetter[e]);
            addParam(choiceParam(id, nm, trigNames, defTrig[e]));
        }
        // --- random source ---
        addParam(logParam("fluct1", "Fluct1 Rate", 0.05f, 50.0f, 0.5f, "Hz", 2));
        addParam(logParam("fluct2", "Fluct2 Rate", 0.05f, 50.0f, 3.0f, "Hz", 2));
        addParam(logParam("slew", "Slew", 1.0f, 3000.0f, 100.0f, "ms", 0));
        addParam(floatParam("dist", "Dist", -100.0f, 100.0f, 0.0f, "%", 0));
        addParam(choiceParam("pulsesrc", "Pulse Src", {"Clock", "Keys", "Sync"}, psClock));
        addParam(logParam("pulserate", "Pulse Rate", 0.1f, 30.0f, 2.0f, "Hz", 2));
        addParam(choiceParam("pulsediv", "Pulse Div", names(kDivNames, kNumDivs), 3));
        addParam(intParam("states", "States N", 1, 6, 3));
        // --- play + setup ---
        addParam(choiceParam("voices", "Voices", {"Mono", "2", "3", "4", "5", "6"}, 3));
        addParam(choiceParam("priority", "Priority", {"Low", "High", "Last"}, pLast));
        addParam(floatParam("vintage", "Vintage", 0.0f, 100.0f, 20.0f, "%", 0));
        addParam(intParam("bend", "Bend Range", 0, 24, 2, "st"));
        addParam(choiceParam("keyfollow", "Key Follow", names(kKeyFollowNames, kKeyFollowCount), 0));
        addParam(boolParam("mpe", "MPE", false));
        // 2x by default where the CPU allows it; 32-bit MPCs/Force (Cortex-A17) default to 1x.
        addParam(choiceParam("quality", "Quality", {"1x", "2x"}, kDefaultQuality));
        addParam(floatParam("wheel", "Wheel>Timbre", 0.0f, 100.0f, 50.0f, "%", 0));
        // --- matrix slots ---
        for (int s = 0; s < kNumSlots; ++s)
        {
            char id[32], nm[32];
            std::snprintf(id, sizeof id, "m%dsrc", s + 1); std::snprintf(nm, sizeof nm, "M%d Source", s + 1);
            addParam(choiceParam(id, nm, srcNames, sOff));
            std::snprintf(id, sizeof id, "m%ddst", s + 1); std::snprintf(nm, sizeof nm, "M%d Dest", s + 1);
            addParam(choiceParam(id, nm, dstNames, dOff));
            std::snprintf(id, sizeof id, "m%damt", s + 1); std::snprintf(nm, sizeof nm, "M%d Depth", s + 1);
            addParam(floatParam(id, nm, -100.0f, 100.0f, 0.0f, "%", 0));
            std::snprintf(id, sizeof id, "m%dvia", s + 1); std::snprintf(nm, sizeof nm, "M%d Via", s + 1);
            addParam(choiceParam(id, nm, viaNames, sOff));
        }
        if (numParams() != kNumParams) mpc::log("Saaristo: parameter count mismatch (%d vs %d)", numParams(), (int)kNumParams);

        addPrograms();

        for (int v = 0; v < kMaxVoices; ++v)
        {
            voices_[v].index = v;
            voices_[v].rng.seed(0xA5A5u + 7919u * (uint32_t)v);
            voices_[v].orbitPhase = 0.17f * (float)v;
        }
        rand_.rng.seed(0xC0FFEEu);
    }

    // ----- lifecycle --------------------------------------------------------
    void prepare(double sampleRate, int /*maxBlockSize*/) override
    {
        sr_ = (float)sampleRate;
        tickRate_ = sr_ / (float)kCtl;
        spring_.prepare(sr_);
        for (auto& v : voices_) v.dc.prepare(sampleRate, 8.0f);
        level_.setTime(20.0f, sampleRate);
        level_.snap(mpc::dsp::dbToGain(get(kLevel)));
        sprWet_.setTime(30.0f, sampleRate);
        sprWet_.snap(get(kSprMix) * 0.01f);
    }

    void reset() override
    {
        for (auto& v : voices_) resetVoice(v, true);
        spring_.reset(); sprHp_.reset(); sprLp_ = 0.0f;
        rand_.reset(tickRate_);
        stackSize_ = 0; sustainPedal_ = false; strikePrev_ = 0.0f; rr_ = 0;
        for (int c = 0; c < 16; ++c) { chBend_[c] = 0.0f; chPressure_[c] = 0.0f; chSlide_[c] = 0.0f; }
        globalBend_ = 0.0f; chanAt_ = 0.0f; slide_ = 0.0f; modWheel_ = 0.0f;
        ctlLeft_ = 0; osPrev_ = -1; lastNote_ = -1;
        level_.snap(mpc::dsp::dbToGain(get(kLevel)));
        sprWet_.snap(get(kSprMix) * 0.01f);
    }

    // ----- audio ------------------------------------------------------------
    void process(mpc::ProcessContext& ctx) override
    {
        readBlockSettings(ctx);
        int pos = 0;
        for (int e = 0; e < ctx.numMidiEvents; ++e)
        {
            const mpc::MidiEvent& ev = ctx.midi[e];
            const int off = mpc::clamp(ev.sampleOffset, 0, ctx.numFrames);
            if (off > pos) { render(ctx, pos, off); pos = off; }
            handleMidi(ev);
        }
        render(ctx, pos, ctx.numFrames);
        finishBlock(ctx);
    }

    bool formatValue(int index, float v, std::string& out) override
    {
        char b[32];
        const mpc::Param& p = param(index);
        if (p.kind == mpc::Param::Kind::Bool || p.kind == mpc::Param::Kind::Choice) return false;
        if (index == kModFreq)
        {
            const float hz = modFreqHz(v, getInt(kModRange) == 1);
            out = hzText(hz); return true;
        }
        if (index == kIn1Lvl || index == kIn2Lvl)
        {
            if (v < 0.005f) { out = "Off"; return true; }
            std::snprintf(b, sizeof b, "%+.1f dB", 20.0 * std::log10((double)v)); out = b; return true;
        }
        if ((index == kDrive || index == kSprMix) && v <= 0.0f) { out = "Off"; return true; }
        if (index == kGlide && v < 0.5f) { out = "Off"; return true; }
        if (index >= kModBase && (index - kModBase) % 4 == kSlotAmt)
        {
            if (std::fabs(v) < 0.5f) std::snprintf(b, sizeof b, "0%%");
            else std::snprintf(b, sizeof b, "%+.0f%%", (double)v);
            out = b; return true;
        }
        if (index == kSymmetry || index == kPanX || index == kFine || index == kPitch)
        {
            const char* sep = p.unit == "%" ? "" : " ";
            if (std::fabs(v) < 0.5f) std::snprintf(b, sizeof b, "0%s%s", sep, p.unit.c_str());
            else std::snprintf(b, sizeof b, "%+.0f%s%s", (double)v, sep, p.unit.c_str());
            out = b; return true;
        }
        if (p.unit == "Hz") { out = hzText(v); return true; }
        if (p.unit == "ms")
        {
            if (v >= 1000.0f) std::snprintf(b, sizeof b, "%.2f s", (double)v * 0.001);
            else std::snprintf(b, sizeof b, "%.0f ms", (double)v);
            out = b; return true;
        }
        if (!p.unit.empty())
        {
            out = p.display(v);
            out += (p.unit == "%") ? "%" : " " + p.unit;
            return true;
        }
        return false;
    }

private:
    // ===================================================================
    // Settings read once per block
    // ===================================================================
    struct Slot { int src, dst, via; float amt; };
    struct Settings
    {
        int os = 2, numVoices = 4, response = rPing, in1 = 0, in2 = 0, modWave = 2, glideMode = gAuto, priority = pLast;
        int pulseSrc = 0, pulseDiv = 3, states = 3, keyFollow = 0;
        bool modHigh = true, modKeys = true, phaseLock = false, foldLpf = true, mpe = false;
        float modKnob = 0.5f, modHz = 300.0f, fm = 0, am = 0, tmod = 0, timbre = 0.2f, sym = 0, order = 0;
        float pitch = 0, fine = 0, glideMs = 0, lpgDecayMs = 420, colour = 0.5f, lpgVel = 0.5f, drive = 0;
        float lvl1 = 1, lvl2 = 1, panX = 0, panY = 0.2f, roomScale = 0.6f, spread = 0.5f, orbit = 0, orbitRate = 0.3f;
        float vintage = 0.04f, bend = 2, wheel = 0.5f;
        float atkInc[4] = {0}, decInc[4] = {0};
        int envMode[4] = {0}, envTrig[4] = {0};
        Slot slots[kNumSlots];
        int numSlots = 0;
        bool strikeRouted = false;
        float foldLpC = 0.2f;
        float bpm = 120.0f;
        bool playing = false;
        double ppqStart = 0.0;
    } s_;

    void readBlockSettings(mpc::ProcessContext& ctx)
    {
        Settings& s = s_;
        s.os = getInt(kQuality) == 1 ? 2 : 1;
        s.numVoices = getInt(kVoices) == 0 ? 1 : getInt(kVoices) + 1;
        s.response = getInt(kResponse);
        s.in1 = getInt(kIn1Src); s.in2 = getInt(kIn2Src);
        s.modWave = getInt(kModWave); s.modHigh = getInt(kModRange) == 1; s.modKeys = getBool(kModKeys);
        s.phaseLock = getBool(kPhaseLock); s.foldLpf = getBool(kFoldLpf); s.mpe = getBool(kMpe);
        s.glideMode = getInt(kGlideMode); s.priority = getInt(kPriority);
        s.pulseSrc = getInt(kPulseSrc); s.pulseDiv = mpc::clamp(getInt(kPulseDiv), 0, kNumDivs - 1);
        s.states = mpc::clamp(getInt(kStates), 1, 6); s.keyFollow = mpc::clamp(getInt(kKeyFollow), 0, kKeyFollowCount - 1);
        s.modKnob = get(kModFreq); s.modHz = modFreqHz(s.modKnob, s.modHigh); s.fm = get(kFm) * 0.01f; s.am = get(kAm) * 0.01f; s.tmod = get(kTimbreMod) * 0.01f;
        s.timbre = get(kTimbre) * 0.01f; s.sym = get(kSymmetry) * 0.01f; s.order = get(kOrder) * 0.01f;
        s.pitch = (float)getInt(kPitch); s.fine = get(kFine) * 0.01f; s.glideMs = get(kGlide);
        s.lpgDecayMs = get(kLpgDecay); s.colour = get(kColour) * 0.01f; s.lpgVel = get(kLpgVel) * 0.01f; s.drive = get(kDrive);
        s.lvl1 = get(kIn1Lvl); s.lvl2 = get(kIn2Lvl);
        s.panX = get(kPanX) * 0.01f; s.panY = get(kPanY) * 0.01f;
        s.roomScale = kRoomScale[mpc::clamp(getInt(kRoom), 0, 4)];
        s.spread = get(kSpread) * 0.01f; s.orbit = get(kOrbit) * 0.01f; s.orbitRate = get(kOrbitRate);
        const float vin = get(kVintage) * 0.01f; s.vintage = vin * vin;   // first half of the knob stays subtle
        s.bend = (float)getInt(kBend); s.wheel = get(kWheel) * 0.01f;
        for (int e = 0; e < 4; ++e)
        {
            const int b = kEnvBase + e * 4;
            s.atkInc[e] = 1.0f / std::fmax(1.0f, get(b + kEnvAtk) * 0.001f * tickRate_);
            s.decInc[e] = 1.0f / std::fmax(1.0f, get(b + kEnvDec) * 0.001f * tickRate_);
            s.envMode[e] = getInt(b + kEnvMode); s.envTrig[e] = getInt(b + kEnvTrig);
        }
        s.numSlots = 0; s.strikeRouted = false;
        for (int k = 0; k < kNumSlots; ++k)
        {
            const int b = kModBase + k * 4;
            Slot sl{getInt(b + kSlotSrc), getInt(b + kSlotDst), getInt(b + kSlotVia), get(b + kSlotAmt) * 0.01f};
            if (sl.src <= sOff || sl.src >= kNumSrc || sl.dst <= dOff || sl.dst >= kNumDst || sl.amt == 0.0f) continue;
            if (sl.via < 0 || sl.via >= kNumSrc) sl.via = sOff;
            if (sl.dst == dStrike) s.strikeRouted = true;
            s.slots[s.numSlots++] = sl;
        }
        s.bpm = mpc::clamp((float)(ctx.transport.tempoValid ? ctx.transport.bpm : 120.0), 20.0f, 400.0f);
        s.playing = ctx.transport.valid && ctx.transport.playing && ctx.transport.ppqValid;
        s.ppqStart = ctx.transport.ppqPos;

        if (s.os != osPrev_)
        {
            for (auto& v : voices_) { v.dec.reset(); v.svf.reset(); v.folder.reset(); v.foldLp = 0.0f; }
            osPrev_ = s.os;
        }
        s.foldLpC = 1.0f - std::exp(-kTwoPi * 2000.0f / (sr_ * (float)s.os));

        // voices above the voice count fall silent
        for (int v = s.numVoices; v < kMaxVoices; ++v) if (voices_[v].active) { voices_[v].gate = false; voices_[v].active = false; }

        rand_.setRates(get(kFluct1), get(kFluct2), get(kSlew), tickRate_);
        rand_.dist = get(kDist) * 0.01f;
        rand_.pulseRate = get(kPulseRate);

        level_.setTarget(mpc::dsp::dbToGain(get(kLevel)));
        sprWet_.setTarget(get(kSprMix) * 0.01f);
        spring_.setFeedback(0.45f + 0.48f * get(kSprLen) * 0.01f);
        const float hpf = get(kSprHpf);
        if (hpf != sprHpfHz_) { sprHp_.setHighpass(hpf, sr_); sprHpfHz_ = hpf; }
        sprLpC_ = 1.0f - std::exp(-kTwoPi * 800.0f * exp2f_(get(kSprTone) * 0.04f) / sr_);
    }

    static float modFreqHz(float knob, bool high)
    {
        return high ? 32.0f * std::pow(8200.0f / 32.0f, knob) : 0.2f * std::pow(80.0f / 0.2f, knob);
    }
    static std::string hzText(float hz)
    {
        char b[32];
        if (hz >= 1000.0f) std::snprintf(b, sizeof b, "%.1f kHz", (double)hz * 0.001);
        else if (hz >= 100.0f) std::snprintf(b, sizeof b, "%.0f Hz", (double)hz);
        else if (hz >= 10.0f) std::snprintf(b, sizeof b, "%.1f Hz", (double)hz);
        else std::snprintf(b, sizeof b, "%.2f Hz", (double)hz);
        return b;
    }
    // ===================================================================
    // The random source (shared by all voices), ticked at control rate.
    // ===================================================================
    struct RandomSource
    {
        Rng rng;
        ColouredNoise cn;
        float white = 0, pink = 0, blue = 0;
        float f1t = 0, f1a = 0, f1b = 0, f2t = 0, f2a = 0, f2b = 0, f1c = 0.01f, f2c = 0.05f;
        float f1rate = 0.5f, f2rate = 3.0f;
        int f1timer = 0, f2timer = 0;
        float quantN1 = 0, quant2N = 0, stored = 0, storedDist = 0, integ = 0, slewC = 0.01f;
        float dist = 0.0f, pulseRate = 2.0f, clockPhase = 0.0f;
        int pulseTicks = 0;
        bool pulseEdge = false, keysFlag = false;
        double freeBeats = 0.0;
        long long divIndex[kNumDivs] = {0};
        bool divEdge[kNumDivs] = {false}, divHigh[kNumDivs] = {false};

        void reset(float tickRate)
        {
            cn.reset();
            f1t = f1a = f1b = f2t = f2a = f2b = 0.0f; f1timer = f2timer = 0;
            quantN1 = quant2N = stored = storedDist = integ = 0.0f;
            clockPhase = 0.0f; pulseTicks = 0; pulseEdge = false; keysFlag = false; freeBeats = 0.0;
            for (int d = 0; d < kNumDivs; ++d) { divIndex[d] = -1; divEdge[d] = divHigh[d] = false; }
            (void)tickRate;
        }
        void setRates(float r1, float r2, float slewMs, float tickRate)
        {
            f1rate = r1; f2rate = r2;
            f1c = 1.0f - std::exp(-kTwoPi * r1 * 1.5f / tickRate);
            f2c = 1.0f - std::exp(-kTwoPi * r2 * 1.5f / tickRate);
            slewC = 1.0f - std::exp(-1.0f / std::fmax(1.0f, slewMs * 0.001f * tickRate));
        }
        void firePulse(int states, float tickRate)
        {
            pulseTicks = (int)(0.005f * tickRate) + 1;      // 5 ms
            pulseEdge = true;
            int count = 0;
            for (int i = 0; i < states; ++i) count += (int)(rng.next() & 1u);
            quantN1 = 2.0f * (float)count / (float)states - 1.0f;
            const uint32_t n = 1u << states;
            quant2N = 2.0f * (float)(rng.next() % n) / (float)(n - 1) - 1.0f;
            stored = 2.0f * (float)(rng.next() & 255u) / 255.0f - 1.0f;
            const float bell = (rng.uni() + rng.uni() + rng.uni()) * (1.0f / 3.0f);
            const float ad = std::fabs(dist);
            const float u = rng.uni();
            const float skew = dist < 0.0f ? std::pow(u, 1.0f + 3.0f * ad) : 1.0f - std::pow(1.0f - u, 1.0f + 3.0f * ad);
            storedDist = 2.0f * lerpf(bell, skew, ad) - 1.0f;
        }
        void tick(const Settings& s, double beatPos, float tickRate)
        {
            white = rng.bi();
            cn.process(white, pink, blue);
            pink *= 3.0f; blue *= 1.5f;
            if (--f1timer <= 0) { f1t = rng.bi(); f1timer = (int)(tickRate / f1rate * (0.4f + 1.2f * rng.uni())) + 1; }
            if (--f2timer <= 0) { f2t = rng.bi(); f2timer = (int)(tickRate / f2rate * (0.4f + 1.2f * rng.uni())) + 1; }
            f1a += f1c * (f1t - f1a); f1b += f1c * (f1a - f1b);
            f2a += f2c * (f2t - f2a); f2b += f2c * (f2a - f2b);

            for (int d = 0; d < kNumDivs; ++d)
            {
                const double q = beatPos / (double)kDivBeats[d];
                const long long idx = (long long)std::floor(q);
                divEdge[d] = idx != divIndex[d];
                divIndex[d] = idx;
                divHigh[d] = (q - (double)idx) < 0.5;
            }
            pulseEdge = false;
            bool fire = false;
            switch (s.pulseSrc)
            {
                case psClock: clockPhase += pulseRate / tickRate; if (clockPhase >= 1.0f) { clockPhase -= std::floor(clockPhase); fire = true; } break;
                case psKeys: fire = keysFlag; break;
                case psSync: default: fire = divEdge[s.pulseDiv]; break;
            }
            keysFlag = false;
            if (fire) firePulse(s.states, tickRate);
            else if (pulseTicks > 0) --pulseTicks;
            integ += slewC * (storedDist - integ);
        }
        float pulseOut() const { return pulseTicks > 0 ? 1.0f : 0.0f; }
    } rand_;

    // ===================================================================
    // MIDI
    // ===================================================================
    void handleMidi(const mpc::MidiEvent& ev)
    {
        const int ch = ev.channel();
        const bool member = s_.mpe && ch != 0 && ch != 15;
        if (ev.isNoteOn()) { noteOn(ev.note(), ev.velocity(), ch); return; }
        if (ev.isNoteOff()) { noteOff(ev.note(), ch); return; }
        if (ev.isAllNotesOff()) { allNotesOff(); return; }
        if (ev.isPitchBend())
        {
            const float b = (float)ev.pitchBend() / 8192.0f;
            if (member) chBend_[ch] = b; else globalBend_ = b;
            return;
        }
        if (ev.isAftertouch())
        {
            const float a = (float)ev.data[1] / 127.0f;
            if (member) chPressure_[ch] = a; else chanAt_ = a;
            return;
        }
        if (ev.status() == 0xA0)   // polyphonic aftertouch
        {
            for (auto& v : voices_) if (v.active && v.key == ev.data[1]) v.polyAt = (float)ev.data[2] / 127.0f;
            return;
        }
        if (ev.isController())
        {
            const int c = ev.controller();
            const float val = (float)ev.controllerValue() / 127.0f;
            if (c == 1) modWheel_ = val;
            else if (c == 74) { if (member) chSlide_[ch] = val; else slide_ = val; }
            else if (c == 64)
            {
                sustainPedal_ = ev.controllerValue() >= 64;
                if (!sustainPedal_)
                {
                    for (auto& v : voices_) if (v.sustained) { v.sustained = false; v.gate = false; }
                }
            }
        }
    }

    float keyFollowNote(float note) const
    {
        return 60.0f + (note - 60.0f) * kKeyFollowFactor[s_.keyFollow];
    }

    void startVoice(Voice& v, int note, int vel, int ch, bool legato, float glideFrom, bool doGlide)
    {
        const bool wasActive = v.active;
        v.key = note; v.channel = ch; v.vel = (float)vel / 127.0f; v.polyAt = 0.0f;
        v.gate = true; v.sustained = false;
        v.age = ++ageCounter_;
        const float target = keyFollowNote((float)note);
        v.pitchTarget = target;
        if (doGlide && s_.glideMs > 0.5f)
        {
            v.pitchNow = glideFrom;
            const float ticks = std::fmax(1.0f, s_.glideMs * 0.001f * tickRate_);
            v.glideInc = (v.pitchTarget - v.pitchNow) / ticks;
            v.gliding = true;
        }
        else { v.pitchNow = target; v.gliding = false; }

        if (!wasActive) resetVoice(v, false);
        if (!legato)
        {
            // vintage: each new note gets its own small offsets
            const float g = s_.vintage;
            v.vPitch = g * 0.12f * v.rng.gauss() * 2.0f;     // semitones (about +-12 cents at full)
            v.vWob = g * 0.25f * v.rng.gauss() * 2.0f;
            v.vTim = g * 0.06f * v.rng.gauss() * 2.0f;
            v.vSym = g * 0.10f * v.rng.gauss() * 2.0f;
            strike(v, v.vel);
            for (int e = 0; e < 4; ++e) gateTrigger_[v.index][e] = true;
        }
        v.active = true; v.everPlayed = true; v.silentTicks = 0;
        focusVoice_ = v.index;
        lastNote_ = note;
        rand_.keysFlag = true;
    }

    void strike(Voice& v, float velocity)
    {
        v.strikePending = true;
        v.strikeAmt = lerpf(1.0f, velocity, s_.lpgVel);
        v.active = true; v.silentTicks = 0;
    }

    void noteOn(int note, int vel, int ch)
    {
        if (s_.numVoices == 1) { monoNoteOn(note, vel, ch); return; }
        // poly: same note -> silent voice -> oldest released -> oldest held
        Voice* pick = nullptr;
        for (int i = 0; i < s_.numVoices; ++i)
        {
            Voice& v = voices_[i];   // with MPE the same note on another channel is another voice
            if (v.active && v.key == note && (!s_.mpe || v.channel == ch)) { pick = &v; break; }
        }
        if (!pick) for (int i = 0; i < s_.numVoices; ++i) { Voice& v = voices_[i]; if (!v.active && (!pick || v.age < pick->age)) pick = &v; }
        if (!pick) for (int i = 0; i < s_.numVoices; ++i) { Voice& v = voices_[i]; if (!v.gate && (!pick || v.age < pick->age)) pick = &v; }
        if (!pick) for (int i = 0; i < s_.numVoices; ++i) { Voice& v = voices_[i]; if (!pick || v.age < pick->age) pick = &v; }
        if (!pick) return;
        // glide: Auto glides from this voice's own last note; Linear/Exp from the last note played
        bool doGlide = false; float from = pick->pitchNow;
        if (s_.glideMode == gAuto) doGlide = pick->everPlayed;
        else if (lastNote_ >= 0) { doGlide = true; from = lastPlayedPitch_; }
        startVoice(*pick, note, vel, ch, false, from, doGlide);
        lastPlayedPitch_ = pick->pitchTarget;
    }

    void noteOff(int note, int ch)
    {
        if (s_.numVoices == 1) { monoNoteOff(note); return; }
        for (int i = 0; i < kMaxVoices; ++i)
        {
            Voice& v = voices_[i];
            if (v.gate && v.key == note && (!s_.mpe || v.channel == ch))
            {
                if (sustainPedal_) v.sustained = true; else v.gate = false;
            }
        }
    }

    // ----- mono: a stack of held keys, winner by priority ---------------------
    struct Held { int note, vel, ch; };
    Held stack_[16];
    int stackSize_ = 0;

    int winner() const
    {
        if (stackSize_ == 0) return -1;
        int w = stackSize_ - 1;
        for (int i = 0; i < stackSize_; ++i)
        {
            if (s_.priority == pLow && stack_[i].note < stack_[w].note) w = i;
            if (s_.priority == pHigh && stack_[i].note > stack_[w].note) w = i;
        }
        return w;
    }
    void monoNoteOn(int note, int vel, int ch)
    {
        for (int i = 0; i < stackSize_; ++i) if (stack_[i].note == note) { removeHeld(i); break; }
        const bool wasHeld = stackSize_ > 0;
        if (stackSize_ == 16) removeHeld(0);
        stack_[stackSize_++] = {note, vel, ch};
        const int w = winner();
        Voice& v = voices_[0];
        if (stack_[w].note == note || !v.gate)
        {
            // a new winning note always strikes the gate
            const bool doGlide = (s_.glideMode == gAuto) ? (wasHeld && v.gate) : (lastNote_ >= 0);
            startVoice(v, stack_[w].note, stack_[w].vel, stack_[w].ch, false, v.pitchNow, doGlide);
        }
    }
    void monoNoteOff(int note)
    {
        int idx = -1;
        for (int i = 0; i < stackSize_; ++i) if (stack_[i].note == note) { idx = i; break; }
        if (idx < 0) return;
        Voice& v = voices_[0];
        const int prevWinner = stack_[winner()].note;
        removeHeld(idx);
        if (stackSize_ == 0)
        {
            if (sustainPedal_) v.sustained = true; else v.gate = false;
            return;
        }
        const int w = winner();
        if (stack_[w].note != prevWinner && v.gate)
        {
            // return to the next held key, legato (no new strike)
            startVoice(v, stack_[w].note, stack_[w].vel, stack_[w].ch, true, v.pitchNow, true);
        }
    }
    void removeHeld(int i)
    {
        for (int k = i; k + 1 < stackSize_; ++k) stack_[k] = stack_[k + 1];
        --stackSize_;
    }
    void allNotesOff()
    {
        stackSize_ = 0; sustainPedal_ = false;
        for (auto& v : voices_) { v.gate = false; v.sustained = false; }
    }

    // ===================================================================
    // Rendering
    // ===================================================================
    void render(mpc::ProcessContext& ctx, int from, int to)
    {
        while (from < to)
        {
            if (ctlLeft_ == 0) { controlTick(from); ctlLeft_ = kCtl; }
            const int n = mpc::clamp(to - from, 0, ctlLeft_);
            renderAudio(ctx, from, n);
            from += n; ctlLeft_ -= n;
        }
    }

    // Value of a matrix source for a voice.
    float source(int id, const Voice& v) const
    {
        switch (id)
        {
            case sWhite: return rand_.white;
            case sPink: return rand_.pink;
            case sBlue: return rand_.blue;
            case sFluct1: return rand_.f1b;
            case sFluct2: return rand_.f2b;
            case sQuantN1: return rand_.quantN1;
            case sQuant2N: return rand_.quant2N;
            case sStored: return rand_.stored;
            case sStoredDist: return rand_.storedDist;
            case sIntegrator: return rand_.integ;
            case sPulse: return rand_.pulseOut();
            case sEnvA: return v.env[0].level;
            case sEnvB: return v.env[1].level;
            case sEnvC: return v.env[2].level;
            case sEnvD: return v.env[3].level;
            case sVelocity: return v.vel;
            case sAftertouch:
            {
                const float chAt = s_.mpe ? chPressure_[v.channel & 15] : chanAt_;
                return chAt > v.polyAt ? chAt : v.polyAt;
            }
            case sQuadAB: return clampv(v.env[0].level + v.env[1].level, 0.0f, 1.0f);
            case sQuadCD: return clampv(v.env[2].level + v.env[3].level, 0.0f, 1.0f);
            case sSlide: return s_.mpe ? chSlide_[v.channel & 15] : slide_;
            case sNotePitch: return clampv((v.pitchNow - 60.0f) / 60.0f, -1.0f, 1.0f);
            case sModWheel: return modWheel_;
            case sModOsc: return v.wobbleCtl;
            default: return 0.0f;
        }
    }

    void controlTick(int blockPos)
    {
        const Settings& s = s_;
        // --- shared clock and random source ---
        double beatPos;
        if (s.playing) beatPos = s.ppqStart + (double)blockPos * (double)s.bpm / (60.0 * (double)sr_);
        else { rand_.freeBeats += (double)kCtl * (double)s.bpm / (60.0 * (double)sr_); beatPos = rand_.freeBeats; }
        rand_.tick(s, beatPos, tickRate_);

        // --- matrix-driven strikes (shared: they rotate through the voices) ---
        if (s.strikeRouted)
        {
            const Voice& fv = voices_[mpc::clamp(focusVoice_, 0, kMaxVoices - 1)];
            float st = 0.0f;
            for (int k = 0; k < s.numSlots; ++k)
            {
                const Slot& sl = s.slots[k];
                if (sl.dst != dStrike) continue;
                const float via = sl.via == sOff ? 1.0f : source(sl.via, fv);
                st += source(sl.src, fv) * sl.amt * via;
            }
            if (st > 0.25f && strikePrev_ <= 0.25f)
            {
                Voice& v = voices_[s.numVoices == 1 ? 0 : (rr_++ % s.numVoices)];
                if (!v.everPlayed) { v.pitchNow = v.pitchTarget = keyFollowNote(lastNote_ >= 0 ? (float)lastNote_ : 60.0f); v.everPlayed = true; }
                if (!v.active) resetVoice(v, false);
                strike(v, 0.9f);
            }
            strikePrev_ = st;
        }

        for (int i = 0; i < s.numVoices; ++i)
        {
            Voice& v = voices_[i];
            if (!v.active) { for (int e = 0; e < 4; ++e) gateTrigger_[i][e] = false; continue; }
            voiceTick(v);
        }
    }

    void voiceTick(Voice& v)
    {
        const Settings& s = s_;
        const float osr = sr_ * (float)s.os;

        // --- Env A-D ---
        for (int e = 0; e < 4; ++e)
        {
            const int trig = s.envTrig[e];
            bool t = false, g = false;
            if (trig == tGate) { t = gateTrigger_[v.index][e]; g = v.gate; }
            else if (trig == tPulse) { t = rand_.pulseEdge; g = rand_.pulseOut() > 0.5f; }
            else if (trig == tChain)
            {
                const FuncGen& prev = v.env[(e + 3) & 3];
                t = prev.attackDone; g = prev.stage == FuncGen::Attack || prev.stage == FuncGen::Hold;
            }
            else if (trig >= tSyncFirst)
            {
                const int d = mpc::clamp(trig - tSyncFirst, 0, kNumDivs - 1);
                t = rand_.divEdge[d]; g = rand_.divHigh[d];
            }
            v.env[e].tick(s.envMode[e], t, g, s.atkInc[e], s.decInc[e], trig == tOff);
            gateTrigger_[v.index][e] = false;
        }

        // --- matrix ---
        float m[kNumDst] = {0};
        for (int k = 0; k < s.numSlots; ++k)
        {
            const Slot& sl = s.slots[k];
            const float via = sl.via == sOff ? 1.0f : source(sl.via, v);
            m[sl.dst] += source(sl.src, v) * sl.amt * via;
        }

        // --- glide ---
        if (v.gliding)
        {
            if (s.glideMode == gExp)
            {
                const float c = onePoleC(1.0f / std::fmax(1.0f, s.glideMs * 0.001f * tickRate_));
                v.pitchNow += (v.pitchTarget - v.pitchNow) * c;
                if (std::fabs(v.pitchTarget - v.pitchNow) < 0.001f) { v.pitchNow = v.pitchTarget; v.gliding = false; }
            }
            else
            {
                v.pitchNow += v.glideInc;
                if ((v.glideInc >= 0.0f && v.pitchNow >= v.pitchTarget) || (v.glideInc < 0.0f && v.pitchNow <= v.pitchTarget))
                { v.pitchNow = v.pitchTarget; v.gliding = false; }
            }
        }

        // --- vintage drift: a slow wander plus a little fast flutter ---
        float driftSt = 0.0f;
        if (s.vintage > 0.0f)
        {
            if (--v.driftTimer <= 0) { v.driftTarget = v.rng.bi(); v.driftTimer = (int)(tickRate_ * (0.3f + 0.7f * v.rng.uni())); }
            v.drift += (v.driftTarget - v.drift) * 0.0008f;
            v.flutter += (v.rng.bi() - v.flutter) * 0.05f;
            driftSt = s.vintage * (v.drift * 0.07f + v.flutter * 0.012f);
        }

        // --- pitch ---
        float bendSt = globalBend_ * s.bend;   // the master channel's bend moves every note
        if (s.mpe) bendSt += chBend_[v.channel & 15] * 48.0f;
        const float note = v.pitchNow + bendSt;
        const float semis = note + s.pitch + s.fine + v.vPitch + driftSt + m[dPitch] * 12.0f;
        const float pHz = clampv(440.0f * exp2f_((semis - 69.0f) * (1.0f / 12.0f)), 1.0f, 0.45f * osr);
        v.pInc = pHz / osr;

        float wHz = s.modHz;
        float wOct = m[dModFreq] * 4.0f + v.vWob * (1.0f / 12.0f) + driftSt * 0.5f / 12.0f;
        if (s.modKeys) wOct += (note - 60.0f) * (1.0f / 12.0f);
        wHz = clampv(wHz * exp2f_(clampv(wOct, -10.0f, 10.0f)), 0.01f, 0.45f * osr);
        v.wInc = wHz / osr;

        // --- bus + folder ---
        v.fm = clampv(s.fm + m[dFm] * 0.5f, 0.0f, 1.0f);
        v.am = clampv(s.am + m[dAm] * 0.5f, 0.0f, 1.0f);
        v.tmod = s.tmod;
        v.timbre = clampv(s.timbre + modWheel_ * s.wheel * 0.5f + m[dTimbre] * 0.5f + v.vTim, 0.0f, 1.0f);
        v.sym = clampv(s.sym + m[dSymmetry] + v.vSym, -1.0f, 1.0f);
        v.symOff = v.sym * 0.3f;
        v.order = clampv(s.order + m[dOrder] * 0.5f, 0.0f, 1.0f);
        const float drv = clampv(s.drive + m[dDrive] * 13.0f, 0.0f, 26.0f);
        v.drive = drv > 0.05f;
        if (v.drive)
        {
            v.drvGain = fastExp2(drv * 0.16609640f);                 // dB -> gain
            v.drvMakeup = 0.5f / (fastTanh(v.drvGain * 0.5f + 0.08f) - fastTanh(0.08f));
        }

        // --- low pass gate (vactrol) ---
        const float noteScale = exp2f_(clampv(-(v.pitchNow - 60.0f) / 48.0f, -1.5f, 1.5f));   // high notes fade faster
        const float decMs = clampv(s.lpgDecayMs * exp2f_(clampv(m[dLpgDecay] * 3.0f, -6.0f, 6.0f)), 5.0f, 30000.0f) * noteScale;
        const float decC = 1.0f / std::fmax(1.0f, decMs * 0.001f * tickRate_);
        const float levelMod = m[dLpgLevel];
        const int resp = s.response;
        if (v.strikePending && resp != rEnv && resp != rEnvVca)
        {
            v.atkTarget = std::fmax(v.vac, v.strikeAmt);
            v.atkTicks = (int)(0.0015f * tickRate_) + 1;    // ~1.5 ms rise
        }
        v.strikePending = false;

        float light;
        if (resp == rEnv || resp == rEnvVca)
        {
            const float tg = clampv(levelMod, 0.0f, 1.2f);
            const float c = tg > v.vac ? 0.35f : (1.0f / std::fmax(1.0f, (0.015f + decMs * 0.00005f) * tickRate_));
            v.vac += (tg - v.vac) * c;
            light = v.vac;
        }
        else
        {
            if (v.atkTicks > 0)
            {
                v.vac += (v.atkTarget - v.vac) / (float)v.atkTicks;
                --v.atkTicks;
            }
            else if (resp == rGate && v.gate)
            {
                const float tg = lerpf(1.0f, v.vel, s.lpgVel);
                v.vac += (tg - v.vac) * 0.06f;
            }
            else if (resp == rVca && v.gate)
            {
                v.vac += (1.0f - v.vac) * 0.3f;
            }
            else
            {
                // release / ping decay: slows down as the cell darkens (vactrol tail)
                const float tail = 0.6f + 1.8f * (1.0f - v.vac) * (1.0f - v.vac);
                v.vac -= v.vac * decC / tail;
                if (v.vac < 1e-6f) v.vac = 0.0f;
            }
            light = clampv(v.vac + levelMod, 0.0f, 1.2f);
        }
        const bool vcaOnly = (resp == rVca || resp == rEnvVca);
        v.filterOn = !vcaOnly;
        const float gTarget = vcaOnly ? light : light * (0.35f + 0.65f * light);
        v.gainInc = (gTarget - v.gain) / (float)(kCtl * s.os);
        if (!vcaOnly)
        {
            const float colour = clampv(s.colour + m[dColour] * 0.5f, 0.0f, 1.0f);
            const float fc = clampv(30.0f * exp2f_(light * (6.5f + 8.0f * colour)), 20.0f, 0.42f * osr);
            v.svf.setG(fastTan(kPi * fc / osr), 1.25f);
        }

        // --- head ---
        v.orbitPhase += s.orbitRate / tickRate_;
        v.orbitPhase -= std::floor(v.orbitPhase);
        float spreadOff = 0.0f;
        if (s.numVoices > 1) spreadOff = s.spread * 0.8f * (2.0f * (float)v.index / (float)(s.numVoices - 1) - 1.0f);
        const float ox = s.orbit * fastSin01(v.orbitPhase + 0.25f), oy = s.orbit * fastSin01(v.orbitPhase);
        const float px = clampv(s.panX + spreadOff + m[dPanX], -1.0f, 1.0f) + ox;
        const float py = clampv(s.panY + m[dPanY] * 0.5f, 0.0f, 1.0f) + oy * 0.7f;
        v.head.setTargets(px, py, s.roomScale, sr_, kCtl);
    }

    void renderAudio(mpc::ProcessContext& ctx, int from, int n)
    {
        if (n <= 0) return;
        float* L = ctx.outputs[0] + from;
        float* R = (ctx.numOutputs > 1 ? ctx.outputs[1] : ctx.outputs[0]) + from;
        const Settings& s = s_;
        const int os = s.os;
        float osBuf[kCtl * kMaxOs];
        float voiceBuf[kCtl];

        for (int vi = 0; vi < s.numVoices; ++vi)
        {
            Voice& v = voices_[vi];
            if (!v.active) continue;
            const int total = n * os;
            renderVoiceOs(v, osBuf, total);
            float peak = 0.0f;
            for (int i = 0; i < n; ++i)
            {
                float y = os == 2 ? v.dec.process(osBuf[2 * i], osBuf[2 * i + 1]) : osBuf[i];
                y = v.dc.process(y);
                voiceBuf[i] = y;
                const float a = std::fabs(y);
                if (a > peak) peak = a;
            }
            for (int i = 0; i < n; ++i) v.head.process(voiceBuf[i], L[i], R[i]);
            v.wobbleCtl = (s.modWave == 0) ? 2.0f * v.wPhase - 1.0f
                        : (s.modWave == 1) ? (v.wPhase < 0.5f ? 1.0f : -1.0f)
                        : 4.0f * std::fabs(v.wPhase - 0.5f) - 1.0f;

            // a released voice that has been silent for 0.3 s is free again
            if (!v.gate && peak < 2e-5f && v.vac < 1e-4f && v.atkTicks == 0)
            {
                v.silentTicks += n;
                if (v.silentTicks > (int)(0.3f * sr_)) { v.active = false; }
            }
            else v.silentTicks = 0;
        }
    }

    // The oversampled voice core: mod osc -> bus -> principal osc -> folder -> mixer -> LPG -> drive.
    void renderVoiceOs(Voice& v, float* out, int total)
    {
        const Settings& s = s_;
        const float wInc = v.wInc, pInc = v.pInc;
        const float fm4 = v.fm * 4.0f, am = v.am, tmod = v.tmod * 0.5f, timbre = v.timbre, symOff = v.symOff;
        const float order = v.order, morphM = (v.sym + 1.0f) * 0.5f;
        const bool useShape = order > 0.001f, useFold = order < 0.999f;
        const float foldC = s.foldLpC;
        const int in1 = s.in1, in2 = s.in2, wave = s.modWave;
        const float lvl1 = s.lvl1, lvl2 = s.lvl2;
        const bool plock = s.phaseLock, drive = v.drive, filt = v.filterOn, lpf = s.foldLpf;
        const float dg = v.drvGain, mk = v.drvMakeup, t008 = fastTanh(0.08f);
        float wp = v.wPhase, pp = v.pPhase, gain = v.gain;
        const float gInc = v.gainInc;

        for (int i = 0; i < total; ++i)
        {
            // ---- mod osc ----
            wp += wInc;
            bool wrapped = false;
            if (wp >= 1.0f) { wp -= 1.0f; wrapped = true; }
            float wob;
            float wSq = 0.0f;
            const bool needSq = wave == 1 || in2 == i2SinWsq || in2 == i2FoldWsq;
            if (needSq)
            {
                float t2 = wp + 0.5f; if (t2 >= 1.0f) t2 -= 1.0f;
                wSq = (wp < 0.5f ? 1.0f : -1.0f) + polyBlep(wp, wInc) - polyBlep(t2, wInc);
            }
            if (wave == 0) wob = 2.0f * wp - 1.0f - polyBlep(wp, wInc);
            else if (wave == 1) wob = wSq;
            else wob = 4.0f * std::fabs(wp - 0.5f) - 1.0f;

            // ---- principal osc: linear through-zero FM, hard sync ----
            const float inc = pInc * (1.0f + fm4 * wob);
            pp += inc;                                   // |inc| < 1, so one step wraps it
            if (pp >= 1.0f) pp -= 1.0f; else if (pp < 0.0f) pp += 1.0f;
            if (plock && wrapped)
            {
                // hard sync, sub-sample accurate: restart where the principal osc would be now
                pp = wp * std::fabs(inc) / (wInc > 1e-9f ? wInc : 1e-9f);
                pp -= (float)(int)pp;
            }
            const float sine = fastSinU(pp);
            const float amg = 1.0f - am * (0.5f - 0.5f * wob);

            // ---- folder / shaper ----
            float fin = 0.0f;
            const float t = clampv(timbre + tmod * wob, 0.0f, 1.0f);
            if (useFold)
            {
                const float A = 0.2f + 1.7f * t;
                fin = v.folder.process(sine * A + symOff, true);
            }
            if (useShape)
            {
                const float w = 0.5f - 0.46f * t;
                const float pd = pp < w ? 0.5f * pp / w : 0.5f + 0.5f * (pp - w) / (1.0f - w);
                const float ys = fastSinU(clampv(pd, 0.0f, 0.99999f));
                const float ym = 2.0f * std::fabs(ys) - 1.0f;
                const float shape = lerpf(ys, ym, morphM * t);
                fin = lerpf(fin, shape, order);
            }
            if (lpf) { v.foldLp += foldC * (fin - v.foldLp); fin = v.foldLp; }
            fin *= amg;

            // ---- input mixer ----
            float a1;
            switch (in1)
            {
                case i1Sine: a1 = sine * amg; break;
                case i1Square:
                {
                    float t2 = pp + 0.5f; if (t2 >= 1.0f) t2 -= 1.0f;
                    const float di = std::fabs(inc);
                    a1 = ((pp < 0.5f ? 1.0f : -1.0f) + polyBlep(pp, di) - polyBlep(t2, di)) * 0.8f * amg;
                    break;
                }
                case i1Tri: a1 = (4.0f * std::fabs(pp - 0.5f) - 1.0f) * amg; break;
                case i1ModOsc: a1 = wob; break;
                case i1Spike:
                {
                    float q = 0.5f + 0.5f * fastSin01(pp + 0.75f);   // peaks at mid-cycle
                    q *= q; const float q4 = q * q; const float q16 = q4 * q4 * q4 * q4;
                    const float wdt = clampv((v.pitchNow - 36.0f) / 60.0f, 0.0f, 1.0f);
                    a1 = (0.85f * sine - 1.4f * lerpf(q16, q4, wdt) + 0.2f) * amg;
                    break;
                }
                case i1Final: default: a1 = fin; break;
            }
            float a2 = 0.0f;
            if (in2 != i2None)
            {
                switch (in2)
                {
                    case i2ModOsc: a2 = wob; break;
                    case i2White: a2 = v.rng.bi() * 0.7f; break;
                    case i2Pink: { float pk, bl; v.noise.process(v.rng.bi(), pk, bl); a2 = pk * 2.5f; break; }
                    case i2Blue: { float pk, bl; v.noise.process(v.rng.bi(), pk, bl); a2 = bl * 1.5f; break; }
                    case i2SinWob: { const float c = fastTanh(3.0f * fastSinU(wp)); a2 = sine * c * 0.95f + 0.03f * sine; break; }
                    case i2SinWsq: a2 = sine * wSq * 0.95f + 0.03f * sine; break;
                    case i2FoldWob: { const float c = fastTanh(3.0f * fastSinU(wp)); a2 = fin * c * 0.95f + 0.03f * fin; break; }
                    case i2FoldWsq: a2 = fin * wSq * 0.95f + 0.03f * fin; break;
                    default: break;
                }
            }
            float y = a1 * lvl1 + a2 * lvl2;

            // ---- low pass gate + drive ----
            gain += gInc;
            if (filt) y = v.svf.lp(y);
            y *= gain;
            if (drive) y = (fastTanh(dg * y + 0.08f) - t008) * mk;
            out[i] = y * 0.4f;
        }
        v.wPhase = wp; v.pPhase = pp; v.gain = gain;
        v.gainInc = 0.0f;   // hold the target until the next tick sets a new ramp
    }

    void finishBlock(mpc::ProcessContext& ctx)
    {
        float* L = ctx.outputs[0];
        float* R = ctx.numOutputs > 1 ? ctx.outputs[1] : nullptr;
        const int n = ctx.numFrames;
        const bool springOn = sprWet_.target() > 0.0f || sprWet_.value() > 1e-4f;
        // equal-power dry/wet, computed at the block ends and ramped (no per-sample cos/sin)
        const float a0 = sprWet_.value() * 1.5707963f;
        for (int i = 0; i < n; ++i) sprWet_.process();
        const float a1 = sprWet_.value() * 1.5707963f;
        float dry = std::cos(a0), w = std::sin(a0);
        const float dDry = (std::cos(a1) - dry) / (float)(n > 0 ? n : 1), dW = (std::sin(a1) - w) / (float)(n > 0 ? n : 1);
        for (int i = 0; i < n; ++i)
        {
            float l = L[i], r = R ? R[i] : l;
            dry += dDry; w += dW;
            if (springOn)
            {
                const float send = sprHp_.process(0.5f * (l + r));
                float wet = spring_.process(send);
                sprLp_ += sprLpC_ * (wet - sprLp_);
                wet = sprLp_;
                l = l * dry + wet * w;
                r = r * dry + wet * w;
            }
            const float g = level_.process();
            L[i] = l * g;
            if (R) R[i] = r * g;
        }
    }

    void resetVoice(Voice& v, bool hard)
    {
        v.folder.reset(); v.svf.reset(); v.dec.reset(); v.dc.reset(); v.noise.reset();
        v.foldLp = 0.0f; v.gain = 0.0f; v.gainInc = 0.0f; v.vac = 0.0f; v.atkTicks = 0;
        v.wPhase = 0.0f; v.pPhase = 0.0f;
        v.head.reset();
        for (auto& e : v.env) e.reset();
        v.silentTicks = 0; v.drift = 0.0f; v.flutter = 0.0f;
        if (hard) { v.active = false; v.gate = false; v.sustained = false; v.key = -1; v.everPlayed = false; v.age = 0; }
    }

    // ===================================================================
    // Built-in programs (original sounds, made for this instrument)
    // ===================================================================
    void addPrograms()
    {
        auto program = [this](const char* name, std::initializer_list<std::pair<int, float>> overrides)
        {
            std::vector<float> v((size_t)numParams());
            for (int i = 0; i < numParams(); ++i) v[(size_t)i] = param(i).def;
            for (const auto& o : overrides) v[(size_t)o.first] = o.second;
            addProgram(name, std::move(v));
        };
        auto slot = [](int k, int field) { return kModBase + 4 * k + field; };
        auto env = [](int e, int field) { return kEnvBase + 4 * e + field; };

        program("Init", {});
        program("Skerry Pluck", {{kTimbre, 55}, {kSymmetry, 15}, {kLpgDecay, 260}, {kColour, 45}, {kLpgVel, 80},
                                 {kDrive, 6}, {kModFreq, 0.62f}, {kFm, 8}, {kSprMix, 18}});
        program("Harbour Bell", {{kTimbre, 30}, {kModFreq, 0.78f}, {kFm, 38}, {kAm, 20}, {kLpgDecay, 1800}, {kColour, 70},
                                 {kSprMix, 28}, {kSprLen, 75}, {kRoom, 2},
                                 {slot(0, kSlotSrc), sEnvA}, {slot(0, kSlotDst), dFm}, {slot(0, kSlotAmt), 40}});
        program("Rain Machine", {{kVoices, 3}, {kPulseSrc, psClock}, {kPulseRate, 5.5f}, {kTimbre, 40}, {kLpgDecay, 180},
                                 {kSprMix, 40}, {kSprLen, 80}, {kOrbit, 40}, {kOrbitRate, 0.2f}, {kRoom, 3},
                                 {slot(0, kSlotSrc), sPulse}, {slot(0, kSlotDst), dStrike}, {slot(0, kSlotAmt), 100},
                                 {slot(1, kSlotSrc), sQuant2N}, {slot(1, kSlotDst), dPitch}, {slot(1, kSlotAmt), 50},
                                 {slot(2, kSlotSrc), sStoredDist}, {slot(2, kSlotDst), dTimbre}, {slot(2, kSlotAmt), 50}});
        program("Lighthouse Pad", {{kResponse, rGate}, {kLpgDecay, 2500}, {kColour, 40}, {kTimbre, 25}, {kTimbreMod, 15},
                                   {kModFreq, 0.55f}, {kOrbit, 55}, {kOrbitRate, 0.15f}, {kRoom, 3}, {kSprMix, 30},
                                   {kVintage, 60}, {kGlide, 80},
                                   {slot(0, kSlotSrc), sFluct1}, {slot(0, kSlotDst), dTimbre}, {slot(0, kSlotAmt), 30},
                                   {slot(1, kSlotSrc), sEnvC}, {slot(1, kSlotDst), dSymmetry}, {slot(1, kSlotAmt), 35}});
        program("Mono Wobble Lead", {{kVoices, 0}, {kModRange, 0}, {kModFreq, 0.45f}, {kModKeys, 0}, {kFm, 3},
                                     {kResponse, rGate}, {kLpgDecay, 350}, {kTimbre, 35}, {kDrive, 10}, {kGlide, 120},
                                     {kGlideMode, gAuto}, {kSprMix, 12},
                                     {slot(0, kSlotSrc), sModWheel}, {slot(0, kSlotDst), dFm}, {slot(0, kSlotAmt), 30}});
        program("Ring Metal", {{kIn1Lvl, 0.5f}, {kIn2Src, i2FoldWsq}, {kIn2Lvl, 0.9f}, {kModFreq, 0.71f}, {kTimbre, 45},
                               {kLpgDecay, 900}, {kColour, 65}, {kSprMix, 25}});
        // hard sync: the mod osc is the master at the bass pitch (two octaves below the
        // principal osc), Env A sweeps the principal osc for the classic sync "zap"
        program("Sync Bass", {{kVoices, 0}, {kPhaseLock, 1}, {kModKeys, 1}, {kModFreq, 0.128f},
                              {kIn1Src, i1Square}, {kTimbre, 10}, {kLpgDecay, 320}, {kColour, 40}, {kDrive, 12},
                              {kSprMix, 0}, {kRoom, 0}, {kLevel, 0},
                              {env(0, kEnvDec), 260},
                              {slot(0, kSlotSrc), sEnvA}, {slot(0, kSlotDst), dPitch}, {slot(0, kSlotAmt), 60}});
    }

    // ===================================================================
    // State
    // ===================================================================
    Voice voices_[kMaxVoices];
    bool gateTrigger_[kMaxVoices][4] = {{false}};
    uint32_t ageCounter_ = 0;
    int focusVoice_ = 0, rr_ = 0, lastNote_ = -1, ctlLeft_ = 0, osPrev_ = -1;
    float lastPlayedPitch_ = 60.0f, strikePrev_ = 0.0f;
    bool sustainPedal_ = false;
    float chBend_[16] = {0}, chPressure_[16] = {0}, chSlide_[16] = {0};
    float globalBend_ = 0.0f, chanAt_ = 0.0f, slide_ = 0.0f, modWheel_ = 0.0f;
    float sr_ = 44100.0f, tickRate_ = 44100.0f / kCtl;
    SpringTank spring_;
    Biquad12 sprHp_;
    float sprHpfHz_ = -1.0f, sprLp_ = 0.0f, sprLpC_ = 0.3f;
    mpc::dsp::Smoother level_, sprWet_;
};

MPC_PLUGIN_ENTRY(Saaristo)
