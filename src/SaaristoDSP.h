// SaaristoDSP.h - the building blocks of the Saaristo voice.
//
// SPDX-License-Identifier: MIT
//
// Everything here is original code written for this plugin (a clean-room design
// from public descriptions of West Coast synthesis; no code, tables or impulse
// responses from any other product). All classes are allocation free after
// construction / prepare() and safe on the audio thread.
//
//   fastSin01        cheap sine of a 0..1 phase (parabolic + one refinement step)
//   polyBlep         2-point band-limited step residual (saw / square corners)
//   TriFolder        five-corner triangle wavefolder with 2-point polyBLAMP corners
//   Svf2             TPT state-variable lowpass (LPG filter), coefficient set per tick
//   Halfband2x       47-tap windowed-sinc halfband decimator (2x -> 1x)
//   Rng              xorshift32 random numbers
//   HeadPanner       per-voice binaural Doppler panner (two ears, moving source, delay taps)
//   SpringTank       four dispersive allpass-loop "springs", mono in, mono out
//   Biquad12         12 dB/oct RBJ high-pass for the spring send

#ifndef SAARISTO_DSP_H
#define SAARISTO_DSP_H

#include <cmath>
#include <cstdint>
#include <cstring>

namespace sa {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;

template <typename T> inline T clampv(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }

// sin(2*pi*p) for any p (wrapped). Max error ~0.001, plenty for an oscillator core.
// p in [0, 1): no wrapping (cheap, no libm call)
inline float fastSinU(float p)
{
    const float x = 2.0f * p - 1.0f;
    float y = 4.0f * x * (1.0f - std::fabs(x));
    y = 0.225f * (y * std::fabs(y) - y) + y;
    return -y;
}

// any p >= -1 (wrapped with an integer cast instead of floor())
inline float fastSin01(float p)
{
    p += 1.0f;
    p -= (float)(int)p;
    const float x = 2.0f * p - 1.0f;                 // sin(2 pi p) = -sin(pi x)
    float y = 4.0f * x * (1.0f - std::fabs(x));       // parabola approximating sin(pi x)
    y = 0.225f * (y * std::fabs(y) - y) + y;          // refinement
    return -y;
}

// 2^x without libm: exponent bits + 5th-order polynomial (error ~1.5e-5, 0.03 cent)
inline float fastExp2(float x)
{
    x = clampv(x, -125.0f, 125.0f);
    int i = (int)x;
    if ((float)i > x) --i;                            // floor for negatives
    const float f = x - (float)i;
    const float p = 1.0f + f * (0.6931472f + f * (0.2402265f + f * (0.0555041f + f * (0.0096181f + f * 0.0013334f))));
    union { uint32_t u; float v; } b;
    b.u = (uint32_t)(i + 127) << 23;
    return p * b.v;
}

// tan(x) for 0 <= x <= ~1.35 (Pade 3/2, ~1% error at the top): SVF coefficients
inline float fastTan(float x)
{
    const float x2 = x * x;
    return x * (15.0f - x2) / (15.0f - 6.0f * x2);
}

// one-pole coefficient 1 - exp(-w) without exp(): accurate for small w, monotone, < 1
inline float onePoleC(float w)
{
    // e^w ~ 1 + w + w^2/2, so 1 - e^-w = (e^w - 1) / e^w ~ (w + w^2/2) / (1 + w + w^2/2)
    if (w <= 0.0f) return 0.0f;
    const float n = w + 0.5f * w * w;
    return n / (1.0f + n);
}

inline float fastTanh(float x)
{
    if (x > 3.0f) return 1.0f;
    if (x < -3.0f) return -1.0f;
    const float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

// 2-point polyBLEP residual. t = phase 0..1, dt = |phase increment|.
inline float polyBlep(float t, float dt)
{
    if (dt <= 0.0f) return 0.0f;
    if (t < dt) { t /= dt; return t + t - t * t - 1.0f; }
    if (t > 1.0f - dt) { t = (t - 1.0f) / dt; return t * t + t + t + 1.0f; }
    return 0.0f;
}

// ---------------------------------------------------------------------------
// Random numbers
// ---------------------------------------------------------------------------
struct Rng
{
    uint32_t s = 0x12345678u;
    void seed(uint32_t v) { s = v ? v : 0x9E3779B9u; }
    uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
    float uni() { return (float)(next() >> 8) * (1.0f / 16777216.0f); }          // [0,1)
    float bi() { return (float)(next() >> 8) * (2.0f / 16777216.0f) - 1.0f; }     // [-1,1)
    float gauss() { return (uni() + uni() + uni() + uni() - 2.0f) * 0.866f; }     // ~N(0, 0.5)
};

// Pink noise (Kellett's economy filter) plus a "blue" output (pink differentiated:
// rises about 3 dB per octave). White in, three colours out.
struct ColouredNoise
{
    float b0 = 0, b1 = 0, b2 = 0, prevPink = 0;
    void reset() { b0 = b1 = b2 = prevPink = 0.0f; }
    void process(float white, float& pink, float& blue)
    {
        b0 = 0.99765f * b0 + white * 0.0990460f;
        b1 = 0.96300f * b1 + white * 0.2965164f;
        b2 = 0.57000f * b2 + white * 1.0526913f;
        pink = (b0 + b1 + b2 + white * 0.1848f) * 0.25f;
        blue = (pink - prevPink) * 1.6f;
        prevPink = pink;
    }
};

// ---------------------------------------------------------------------------
// TriFolder: a parallel-cell wavefolder. Below the first threshold the signal
// passes untouched; every threshold after that reverses the slope, so a sine
// driven harder grows extra folds (five corners each side). Corners are
// smoothed with a 2-point polyBLAMP, which costs one sample of delay.
// Input should stay within +-kMaxIn; output is roughly +-1.
// ---------------------------------------------------------------------------
class TriFolder
{
public:
    static constexpr int kCells = 5;
    static constexpr float kT0 = 0.2f;        // first threshold
    static constexpr float kStep = 0.4f;      // spacing of the others
    static constexpr float kMaxIn = 2.2f;     // = kT0 + kCells * kStep (bounded output)
    static constexpr float kOutGain = 5.0f;   // 1 / kT0: unity peak at the first fold

    void reset() { x1_ = 0.0f; y1_ = 0.0f; }

    // Static curve (odd, piecewise linear). Region r: 0 below kT0, then 1..kCells.
    static float curve(float x)
    {
        const float a = std::fabs(x);
        float y;
        if (a <= kT0) y = a;
        else
        {
            const float u = (a - kT0) * (1.0f / kStep);
            const int r = (int)u;                       // completed cells
            const float f = u - (float)r;
            // peak alternates +kT0 / -kT0 at each threshold
            const float start = (r & 1) ? -kT0 : kT0;
            const float slope = (r & 1) ? 1.0f : -1.0f; // dy per unit u is slope * 2 kT0
            y = start + slope * f * 2.0f * kT0;
        }
        return x < 0.0f ? -y : y;
    }
    static int region(float x)                         // thresholds below |x|
    {
        const float a = std::fabs(x);
        return a < kT0 ? 0 : 1 + (int)((a - kT0) * (1.0f / kStep));
    }
    static float slopeAt(float a)                       // dy/dx at |x| = a (even function)
    {
        if (a < kT0) return 1.0f;
        const int r = (int)((a - kT0) * (1.0f / kStep));
        return (r & 1) ? 1.0f : -1.0f;
    }

    // Returns the folded, corner-smoothed output for the previous input sample.
    float process(float x, bool blamp)
    {
        x = clampv(x, -kMaxIn, kMaxIn);
        float yNow = curve(x);
        float yPrev = y1_;
        if (blamp)
        {
            const float x0 = x1_;
            const float dx = x - x0;
            if (dx != 0.0f && (region(x0) != region(x) || (x0 < 0.0f) != (x < 0.0f)))
            {
                const float lo = x0 < x ? x0 : x, hi = x0 < x ? x : x0;
                const float dir = dx > 0.0f ? 1.0f : -1.0f;
                for (int k = 0; k <= kCells - 1; ++k)
                {
                    const float t = kT0 + (float)k * kStep;
                    for (int sgn = -1; sgn <= 1; sgn += 2)
                    {
                        const float c = t * (float)sgn;
                        if (c <= lo || c >= hi) continue;
                        const float d = (c - x0) / dx;               // crossing at n-1+d
                        const float sBefore = slopeAt(std::fabs(c - dir * 1e-4f));
                        const float sAfter = slopeAt(std::fabs(c + dir * 1e-4f));
                        const float delta = (sAfter - sBefore) * dx; // change of dy/dn
                        const float e = 1.0f - d;
                        yPrev += delta * e * e * e * (1.0f / 6.0f);
                        yNow += delta * d * d * d * (1.0f / 6.0f);
                    }
                }
            }
        }
        x1_ = x;
        y1_ = yNow;
        return yPrev * kOutGain;
    }

private:
    float x1_ = 0.0f, y1_ = 0.0f;
};

// ---------------------------------------------------------------------------
// TPT state-variable lowpass. setG() takes g = tan(pi * fc / fs).
// ---------------------------------------------------------------------------
struct Svf2
{
    float g = 0.1f, k = 1.4f, a1 = 0, a2 = 0, a3 = 0, ic1 = 0, ic2 = 0;
    void reset() { ic1 = ic2 = 0.0f; }
    void setG(float gg, float damping)
    {
        g = gg; k = damping;
        a1 = 1.0f / (1.0f + g * (g + k));
        a2 = g * a1;
        a3 = g * a2;
    }
    float lp(float x)
    {
        const float v3 = x - ic2;
        const float v1 = a1 * ic1 + a2 * v3;
        const float v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2.0f * v1 - ic1;
        ic2 = 2.0f * v2 - ic2;
        return v2;
    }
};

// ---------------------------------------------------------------------------
// 2x -> 1x decimator: windowed-sinc halfband FIR (Blackman-Harris window).
// Every other tap is zero, so 24 multiplies per output sample.
// ---------------------------------------------------------------------------
class Halfband2x
{
public:
    static constexpr int kTaps = 47;            // odd; centre at 23
    Halfband2x() { design(); reset(); }
    void reset() { std::memset(buf_, 0, sizeof(buf_)); pos_ = 0; }
    // Push two input samples (at 2x), get one output sample (at 1x).
    float process(float a, float b)
    {
        push(a); push(b);
        const float* x = buf_ + pos_;           // x[0] oldest .. x[kTaps-1] newest
        float acc = x[kCentre] * centreGain_;
        for (int i = 0; i < kNz; ++i)
        {
            const int j = nzIdx_[i];
            acc += h_[i] * (x[j] + x[kTaps - 1 - j]);
        }
        return acc;
    }
private:
    static constexpr int kCentre = kTaps / 2;
    static constexpr int kNz = (kCentre + 1) / 2; // odd offsets from the centre
    void push(float v)
    {
        buf_[pos_] = v; buf_[pos_ + kTaps] = v;
        pos_ = (pos_ + 1) % kTaps;
    }
    void design()
    {
        int n = 0;
        for (int j = 0; j < kCentre; ++j)
        {
            const int m = kCentre - j;          // distance from centre
            if ((m & 1) == 0) continue;         // halfband: even offsets are zero
            const double t = (double)m;
            const double sinc = std::sin(3.14159265358979 * t * 0.5) / (3.14159265358979 * t);
            const double w = (double)j / (double)(kTaps - 1);
            const double win = 0.35875 - 0.48829 * std::cos(2 * 3.14159265358979 * w)
                             + 0.14128 * std::cos(4 * 3.14159265358979 * w)
                             - 0.01168 * std::cos(6 * 3.14159265358979 * w);
            h_[n] = (float)(sinc * win);
            nzIdx_[n] = j;
            ++n;
        }
        // normalise DC gain to exactly 1
        double sum = 0.5;
        for (int i = 0; i < kNz; ++i) sum += 2.0 * h_[i];
        for (int i = 0; i < kNz; ++i) h_[i] = (float)(h_[i] / sum);
        centreGain_ = (float)(0.5 / sum);
    }
    float h_[kNz] = {0};
    int nzIdx_[kNz] = {0};
    float centreGain_ = 0.5f;
    float buf_[2 * kTaps] = {0};
    int pos_ = 0;
};

// ---------------------------------------------------------------------------
// HeadPanner: a sound source at (x, y) metres in front of a listener whose
// ears sit at (-0.09, 0) and (+0.09, 0). Each ear hears the source through its
// own delay (distance / speed of sound), gain (distance) and lowpass (distance
// and head shadow). Moving the source bends the pitch (Doppler) because the
// delays move. One early reflection per ear gives a sense of room.
// Call setTargets() once per control tick; process() per sample.
// ---------------------------------------------------------------------------
class HeadPanner
{
public:
    static constexpr int kBuf = 4096;           // 93 ms at 44.1 kHz
    void reset()
    {
        std::memset(buf_, 0, sizeof(buf_));
        w_ = 0; lpL_ = lpR_ = 0.0f; first_ = true;
    }
    // Geometry in metres; roomScale 0 means "Off": plain equal-power pan from x.
    void setTargets(float px, float py, float roomScale, float sr, int tickLen)
    {
        if (roomScale <= 0.0f)
        {
            bypass_ = true;
            const float pan = clampv(px, -1.0f, 1.0f);
            const float a = (pan + 1.0f) * 0.25f * kPi;
            tgGainL_ = std::cos(a) * 1.4142f; tgGainR_ = std::sin(a) * 1.4142f;
            rampTo(tickLen);
            return;
        }
        bypass_ = false;
        const float ear = 0.09f;
        const float x = px * roomScale, y = 0.12f + py * roomScale;
        const float dL = std::sqrt((x + ear) * (x + ear) + y * y);
        const float dR = std::sqrt((x - ear) * (x - ear) + y * y);
        const float spm = sr / 343.0f;          // samples per metre
        tgDelL_ = clampv(dL * spm, 1.0f, (float)(kBuf - 4));
        tgDelR_ = clampv(dR * spm, 1.0f, (float)(kBuf - 4));
        const float ref = 0.35f;
        tgGainL_ = (ref + 0.25f) / (dL + 0.25f) * 1.2f;
        tgGainR_ = (ref + 0.25f) / (dR + 0.25f) * 1.2f;
        // reflection: an image source behind the listener, further away
        const float refl = roomScale * 1.6f;
        tgRefDelL_ = clampv((dL + refl) * spm, 1.0f, (float)(kBuf - 4));
        tgRefDelR_ = clampv((dR + refl * 1.07f) * spm, 1.0f, (float)(kBuf - 4));
        tgRefGain_ = 0.30f * (ref + 0.25f) / (dL + refl + 0.25f) * 1.5f;
        // head shadow + air absorption: lowpass coefficient per ear
        const float side = x / (std::sqrt(x * x + y * y) + 1e-3f);    // -1 left .. +1 right
        const float baseHz = 16000.0f / (1.0f + 0.15f * (dL + dR));
        const float hzL = baseHz * (side > 0.0f ? (1.0f - 0.75f * side) : 1.0f);
        const float hzR = baseHz * (side < 0.0f ? (1.0f + 0.75f * side) : 1.0f);
        cL_ = onePoleC(kTwoPi * clampv(hzL, 300.0f, 18000.0f) / sr);
        cR_ = onePoleC(kTwoPi * clampv(hzR, 300.0f, 18000.0f) / sr);
        rampTo(tickLen);
    }
    void process(float in, float& outL, float& outR)
    {
        delL_ += dDelL_; delR_ += dDelR_; gainL_ += dGainL_; gainR_ += dGainR_;
        refDelL_ += dRefDelL_; refDelR_ += dRefDelR_; refGain_ += dRefGain_;
        if (bypass_) { outL += in * gainL_; outR += in * gainR_; buf_[w_] = in; w_ = (w_ + 1) & (kBuf - 1); return; }
        buf_[w_] = in;
        const float refl = read(refDelL_) * refGain_;     // one early reflection, heard by both ears
        const float l = read(delL_) * gainL_ + refl;
        const float r = read(delR_) * gainR_ - refl * 0.8f;
        w_ = (w_ + 1) & (kBuf - 1);
        lpL_ += cL_ * (l - lpL_);
        lpR_ += cR_ * (r - lpR_);
        outL += lpL_;
        outR += lpR_;
    }
private:
    float read(float d) const
    {
        const float pos = (float)(w_ + kBuf) - d;      // always positive (d < kBuf)
        const int ip = (int)pos;
        const float f = pos - (float)ip;
        const int i0 = ip & (kBuf - 1);
        const int i1 = (i0 + 1) & (kBuf - 1);
        return buf_[i0] + f * (buf_[i1] - buf_[i0]);
    }
    void rampTo(int n)
    {
        if (first_)
        {
            delL_ = tgDelL_; delR_ = tgDelR_; gainL_ = tgGainL_; gainR_ = tgGainR_;
            refDelL_ = tgRefDelL_; refDelR_ = tgRefDelR_; refGain_ = tgRefGain_;
            dDelL_ = dDelR_ = dGainL_ = dGainR_ = dRefDelL_ = dRefDelR_ = dRefGain_ = 0.0f;
            first_ = false;
            return;
        }
        const float inv = 1.0f / (float)(n > 0 ? n : 1);
        dDelL_ = (tgDelL_ - delL_) * inv; dDelR_ = (tgDelR_ - delR_) * inv;
        dGainL_ = (tgGainL_ - gainL_) * inv; dGainR_ = (tgGainR_ - gainR_) * inv;
        dRefDelL_ = (tgRefDelL_ - refDelL_) * inv; dRefDelR_ = (tgRefDelR_ - refDelR_) * inv;
        dRefGain_ = (tgRefGain_ - refGain_) * inv;
    }
    float buf_[kBuf] = {0};
    int w_ = 0;
    bool bypass_ = true, first_ = true;
    float delL_ = 1, delR_ = 1, gainL_ = 1, gainR_ = 1, refDelL_ = 1, refDelR_ = 1, refGain_ = 0;
    float dDelL_ = 0, dDelR_ = 0, dGainL_ = 0, dGainR_ = 0, dRefDelL_ = 0, dRefDelR_ = 0, dRefGain_ = 0;
    float tgDelL_ = 1, tgDelR_ = 1, tgGainL_ = 1, tgGainR_ = 1, tgRefDelL_ = 1, tgRefDelR_ = 1, tgRefGain_ = 0;
    float cL_ = 1, cR_ = 1, lpL_ = 0, lpR_ = 0;
};

// ---------------------------------------------------------------------------
// RBJ biquad high-pass (12 dB/oct), transposed direct form II.
// ---------------------------------------------------------------------------
struct Biquad12
{
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    void reset() { z1 = z2 = 0.0f; }
    void setHighpass(float hz, float sr)
    {
        const float w = kTwoPi * clampv(hz, 10.0f, 0.45f * sr) / sr;
        const float cs = std::cos(w), alpha = std::sin(w) / (2.0f * 0.7071f);
        const float a0 = 1.0f + alpha;
        b0 = (1.0f + cs) * 0.5f / a0; b1 = -(1.0f + cs) / a0; b2 = b0;
        a1 = -2.0f * cs / a0; a2 = (1.0f - alpha) / a0;
    }
    float process(float x)
    {
        const float y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};

// ---------------------------------------------------------------------------
// SpringTank: four springs in parallel. Each spring is a delay loop with a
// chain of "stretched" allpasses (z^-2) that delay low frequencies more than
// high ones, which turns every echo into the familiar descending chirp, plus a
// lowpass for the transducer bandwidth. Mono in, mono out.
// The four springs run in lockstep with their state stored lane by lane, so
// the compiler can process them with 4-wide SIMD (NEON on the MPC).
// It runs at half the sample rate (a spring's bandwidth is well under 5 kHz):
// the send is lowpassed and averaged in pairs, the output linearly
// interpolated. It falls asleep (costs nothing) when input and tail are silent.
// ---------------------------------------------------------------------------
class SpringTank
{
public:
    static constexpr int kSprings = 4;
    static constexpr int kAllpass = 10;
    static constexpr int kMaxDelay = 4096;      // power of two

    void prepare(float srFull)
    {
        const float sr = srFull * 0.5f;                          // the tank runs at half rate
        sendC_ = 1.0f - std::exp(-kTwoPi * 5500.0f / srFull);
        const float ms[kSprings] = {29.3f, 35.9f, 43.1f, 51.7f};
        for (int s = 0; s < kSprings; ++s)
        {
            len_[s] = clampv((int)(ms[s] * 0.001f * sr), 16, kMaxDelay - 1);
            ap_[s] = 0.58f + 0.03f * (float)s;
            sign_[s] = (s & 1) ? -1.0f : 1.0f;
        }
        lpC_ = 1.0f - std::exp(-kTwoPi * 4200.0f / sr);
        reset();
    }
    void reset()
    {
        std::memset(dl_, 0, sizeof(dl_));
        std::memset(s1_, 0, sizeof(s1_));
        std::memset(s2_, 0, sizeof(s2_));
        std::memset(lp_, 0, sizeof(lp_));
        w_ = 0; quiet_ = 0; send_ = 0.0f; prevIn_ = 0.0f; odd_ = false; y0_ = y1_ = 0.0f;
    }
    void setFeedback(float fb) { fb_ = clampv(fb, 0.0f, 0.95f); }
    bool asleep() const { return asleep_; }

    // Full-rate in, full-rate out.
    float process(float inFull)
    {
        if (asleep_)
        {
            if (std::fabs(inFull) < 1e-6f) return 0.0f;
            asleep_ = false; quiet_ = 0;
        }
        send_ += sendC_ * (inFull - send_);
        if (!odd_) { prevIn_ = send_; odd_ = true; return lerpf(y0_, y1_, 0.5f); }
        odd_ = false;
        y0_ = y1_;
        y1_ = core(0.5f * (prevIn_ + send_));
        return y0_;
    }
private:
    float core(float in)
    {
        float v[kSprings];
        for (int s = 0; s < kSprings; ++s) v[s] = dl_[s][(w_ - len_[s]) & (kMaxDelay - 1)];
        // dispersion: H(z) = (a + z^-2) / (1 + a z^-2), canonical form (two states)
        for (int k = 0; k < kAllpass; ++k)
        {
            float* s1 = s1_[k];
            float* s2 = s2_[k];
            for (int s = 0; s < kSprings; ++s)
            {
                const float w = v[s] - ap_[s] * s2[s];
                v[s] = ap_[s] * w + s2[s];
                s2[s] = s1[s];
                s1[s] = w;
            }
        }
        float out = 0.0f;
        for (int s = 0; s < kSprings; ++s)
        {
            lp_[s] += lpC_ * (v[s] - lp_[s]);
            out += lp_[s];
            dl_[s][w_] = in + fb_ * sign_[s] * lp_[s];
        }
        w_ = (w_ + 1) & (kMaxDelay - 1);
        if (std::fabs(in) < 1e-6f && std::fabs(out) < 1e-6f)
        {
            if (++quiet_ > kMaxDelay * 2) { reset(); asleep_ = true; }
        }
        else quiet_ = 0;
        return out * 0.45f;
    }
    float send_ = 0.0f, sendC_ = 0.5f, prevIn_ = 0.0f, y0_ = 0.0f, y1_ = 0.0f;
    bool odd_ = false;
    float dl_[kSprings][kMaxDelay] = {{0}};
    float s1_[kAllpass][kSprings] = {{0}};
    float s2_[kAllpass][kSprings] = {{0}};
    float lp_[kSprings] = {0};
    float ap_[kSprings] = {0.6f, 0.6f, 0.6f, 0.6f};
    float sign_[kSprings] = {1, -1, 1, -1};
    int len_[kSprings] = {1300, 1580, 1900, 2280};
    int w_ = 0;
    float lpC_ = 0.4f, fb_ = 0.7f;
    bool asleep_ = false;
    int quiet_ = 0;
};

} // namespace sa

#endif
