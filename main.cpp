// ============================================================================
//  softmodem.cpp -- single-file sound-card telephone modem, Qt 5.12
//                   (Linux / macOS / Windows, no moc needed)
//
//  A real DSP softmodem: PC speaker + microphone (or line coupling /
//  direct audio cable) as the "phone line". AT command set, DTMF dialer,
//  TCP "serial port" bridge so telnet / chat / pppd can drive it.
//
//  Line modes (AT+MODE=xxx or --mode):
//     BELL103  300 bps FSK full duplex   (real-modem compatible)
//     V21      300 bps FSK full duplex   (real-modem compatible)
//     V23      1200/75 bps FSK           (caller tx 75 / rx 1200, viewdata)
//     BELL202  1200 bps FSK half duplex  (APRS tones)
//     V22      1200 bps DPSK full duplex (experimental, softmodem-to-softmodem)
//
//  NOT 56k: V.90/V.92 requires a digital PCM trunk + the network's 8 kHz
//  clock. No sound card can do that. 300..1200 is the honest range here.
//  1200-baud modes want >= 16 kHz sample rate (default 48 kHz is fine).
//
//  Build:  QT += core multimedia / CONFIG += console c++11 / SOURCES += softmodem.cpp
//          qmake && make
//  Run:    ./softmodem --list | --selftest | --term | --tcp 6500
//          telnet 127.0.0.1 6500  ->  AT+MODE=V21 / ATDT5551234 / ATA / ATH
//
//  DSP is plain C++ (SECTION 1, testable headless); Qt is SECTION 2.
//  MIT / public domain. Have fun.
// ============================================================================

#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <vector>
#include <string>
#include <algorithm>

static const double PI  = 3.14159265358979323846;
static const double PI2 = 6.28318530717958647692;

// ============================================================================
//  SECTION 1: pure DSP
// ============================================================================

// ---- UART framer: bytes -> async bits (idle=1, start=0, 8 LSB-first, stop=1)
struct UartTx {
    std::deque<uint8_t> q;
    uint16_t frame = 0; int bitsLeft = 0;
    void send(uint8_t b) { q.push_back(b); }
    bool idle() const { return bitsLeft == 0 && q.empty(); }
    size_t pending() const { return q.size() + (bitsLeft ? 1 : 0); }
    int nextBit() {
        if (bitsLeft == 0) {
            if (q.empty()) return 1;                     // idle mark
            frame = (uint16_t)(0x200 | (q.front() << 1)); // stop|data|start
            q.pop_front(); bitsLeft = 10;
        }
        int b = frame & 1; frame >>= 1; --bitsLeft; return b;
    }
};

// ---- sliding boxcar I/Q correlator for one tone, O(1)/sample ---------------
struct BoxIQ {
    int N = 0, pos = 0; double si = 0, sq = 0, ph = 0, inc = 0;
    std::vector<double> bi, bq;
    void config(double fs, double freq, int n) {
        N = n; pos = 0; si = sq = ph = 0; inc = PI2 * freq / fs;
        bi.assign(N, 0.0); bq.assign(N, 0.0);
    }
    double push(double x) {                              // returns |corr|^2
        double c = std::cos(ph), s = std::sin(ph);
        ph += inc; if (ph >= PI2) ph -= PI2;
        double i = x * c, q = x * s;
        si += i - bi[pos]; sq += q - bq[pos];
        bi[pos] = i; bq[pos] = q; if (++pos == N) pos = 0;
        return si * si + sq * sq;
    }
};

// ---- continuous-phase FSK modulator ----------------------------------------
struct FskTx {
    double fs = 8000, spb = 1, mark = 0, space = 0, gain = 0.5;
    double ph = 0, inc = 0, rem = 0;
    UartTx uart;
    void config(double fs_, double mark_, double space_, int baud, double g) {
        fs = fs_; mark = mark_; space = space_; gain = g;
        spb = fs / baud; rem = 0; ph = 0; inc = PI2 * mark / fs;
    }
    void render(float* out, int n) {
        for (int i = 0; i < n; ++i) {
            if (rem <= 0) { inc = PI2 * (uart.nextBit() ? mark : space) / fs; rem += spb; }
            rem -= 1.0;
            ph += inc; if (ph >= PI2) ph -= PI2;
            out[i] = (float)(gain * std::sin(ph));
        }
    }
};

// ---- UART decoder from per-sample soft mark/space stream -------------------
struct UartSoftRx {
    double spb = 1; int N = 1;
    std::vector<float> hist; int hp = 0; long long idx = 0;
    bool idle = true; int k = 0; long long due = 0; double anchor = 0; uint8_t sh = 0;
    double lastSoft = 1, recentMax = 0;
    std::deque<uint8_t> out;
    void config(double fs, int baud) {
        spb = fs / baud; N = (int)llround(spb);
        hist.assign(2 * N + 64, 0.f); hp = 0; idx = 0; idle = true;
        lastSoft = 1; recentMax = 0;
    }
    long long dueFor(int kk) const { return (long long)llround(anchor + (kk + 0.5) * spb + N / 6.0); }
    float at(long long t) const {
        long long back = idx - t;
        if (back < 0 || back >= (long long)hist.size()) return 0.f;
        int p = hp - 1 - (int)back; while (p < 0) p += (int)hist.size();
        return hist[p];
    }
    float atF(double t) const {
        long long f = (long long)std::floor(t); double fr = t - f;
        return (float)(at(f) * (1 - fr) + at(f + 1) * fr);
    }
    void reset() { idle = true; lastSoft = 1; recentMax = 0; }
    void push(float soft) {
        hist[hp] = soft; if (++hp == (int)hist.size()) hp = 0;
        if (idle) {
            if (lastSoft > 0 && soft <= 0 && recentMax > 0.25) {
                // boxcar delay ~N/2: bit k is fully in-window at edge+(k+1)*N
                double frac = lastSoft / (lastSoft - soft + 1e-12);
                idle = false; k = 0; anchor = idx - 1 + frac; due = dueFor(0);
            }
        } else if (idx >= due) {
            double c = anchor + (k + 0.5) * spb;         // fractional bit center
            float v = atF(c + N / 6.0) + atF(c) + atF(c - N / 6.0);
            int bit = v > 0 ? 1 : 0;
            if (k == 0) {                                // start-bit confirm
                if (bit) idle = true;
                else { k = 1; sh = 0; due = dueFor(1); }
            } else if (k <= 8) {                         // data, LSB first
                sh |= (uint8_t)(bit << (k - 1)); ++k; due = dueFor(k);
            } else {                                     // stop bit
                if (bit) out.push_back(sh);
                idle = true;
            }
        }
        recentMax = std::max(recentMax * 0.999, (double)soft);
        lastSoft = soft; ++idx;
    }
};

// ---- FSK demodulator: 2 correlators + carrier detect + gated UART ----------
struct FskRx {
    BoxIQ m, s; UartSoftRx uart;
    int N = 1; double fs = 8000, msps = 0.125;
    double peak = 0, energy = 0, soft = 0;
    long long onCnt = 0, offCnt = 0, onThr = 1, offThr = 1;
    bool carrier = false, wasCarrier = false;
    double b0=1,b1=0,b2=0,a1=0,a2=0, x1=0,x2=0,y1=0,y2=0; bool hp=false;
    int os = 1; double prevX = 0;
    void config(double fs_, double mark, double space, int baud, double hpHz = 0) {
        os = (fs_ / baud < 12.0) ? 2 : 1;                // interpolate slow inputs
        fs = fs_ * os; N = (int)llround(fs / baud); msps = 1000.0 / fs;
        m.config(fs, mark, N); s.config(fs, space, N); uart.config(fs, baud);
        prevX = 0;
        peak = 0; carrier = wasCarrier = false; onCnt = offCnt = 0;
        onThr = (long long)(fs * 0.02); offThr = (long long)(fs * 0.5);
        hp = hpHz > 0; x1=x2=y1=y2=0;
        if (hp) {                                        // 2-pole RBJ highpass
            double w0 = PI2 * hpHz / fs, cw = std::cos(w0), al = std::sin(w0) / 1.4142;
            double a0 = 1 + al;
            b0 = (1 + cw) / 2 / a0; b1 = -(1 + cw) / a0; b2 = b0;
            a1 = -2 * cw / a0; a2 = (1 - al) / a0;
        }
    }
    void push(float x_) {
        if (os == 2) { pushOne((float)((prevX + x_) * 0.5)); prevX = x_; }
        pushOne(x_);
    }
    void pushOne(float x_) {
        double x = x_;
        if (hp) {
            double y = b0*x + b1*x1 + b2*x2 - a1*y1 - a2*y2;
            x2 = x1; x1 = x; y2 = y1; y1 = y; x = y;
        }
        double m2 = m.push(x), s2 = s.push(x);
        energy = m2 + s2;
        soft = (m2 - s2) / (m2 + s2 + 1e-12);
        peak = std::max(energy, peak * 0.99995);
        double thr = std::max(peak * 0.06, (double)N * N * 1e-5);
        if (energy > thr) { offCnt = 0; if (++onCnt > onThr) carrier = true; }
        else              { onCnt = 0; if (++offCnt > offThr) carrier = false; }
        if (carrier && !wasCarrier) uart.reset();
        wasCarrier = carrier;
        if (carrier) uart.push((float)soft);             // RLSD gates RX data
    }
};

// ---- V.22-style 1200 bps DPSK: 600 baud symbols, 2 bits each ---------------
struct DpskTx {
    double fs = 8000, spb = 1, baseInc = 0, gain = 0.5, ph = 0, rem = 0;
    UartTx uart;
    static double deltaFor(int d) {          // V.22 dibit -> phase change
        static const double t[4] = { PI/2, 0, PI, 3*PI/2 }; // 00,01,10,11
        return t[d & 3];
    }
    void config(double fs_, double fc, double g) {
        fs = fs_; spb = fs / 600.0; baseInc = PI2 * fc / fs; gain = g;
        ph = 0; rem = 0;
    }
    void render(float* out, int n) {
        for (int i = 0; i < n; ++i) {
            if (rem <= 0) {
                int b0 = uart.nextBit(), b1 = uart.nextBit();
                ph += deltaFor((b0 << 1) | b1);          // differential jump
                rem += spb;
            }
            rem -= 1.0;
            ph += baseInc; if (ph >= PI2) ph -= PI2;
            out[i] = (float)(gain * std::sin(ph));
        }
    }
};

struct DpskRx {
    int N = 1, pos = 0; double si = 0, sq = 0, ph = 0, inc = 0, fs = 8000, spb = 1;
    std::vector<double> bi, bq, hi, hq; int hp = 0; long long idx = 0;
    double strobe = 0; bool havePrev = false;
    double pi_ = 0, pq_ = 0;
    int ustate = 0, nbits = 0; uint8_t sh = 0;
    double peak = 0, level = 0; long long onCnt = 0, offCnt = 0, onThr = 1, offThr = 1;
    bool carrier = false, wasCarrier = false;
    int os = 1; double prevX = 0;
    std::deque<uint8_t> out;
    void config(double fs_, double fc) {
        os = (fs_ / 600.0 < 12.0) ? 2 : 1;
        fs = fs_ * os; spb = fs / 600.0; N = (int)llround(spb);
        pos = 0; si = sq = ph = 0; inc = PI2 * fc / fs;
        bi.assign(N, 0.0); bq.assign(N, 0.0);
        hi.assign(4 * N + 64, 0.0); hq.assign(4 * N + 64, 0.0);
        hp = 0; idx = 0; strobe = N; havePrev = false; ustate = 0; prevX = 0;
        peak = 0; carrier = wasCarrier = false; onCnt = offCnt = 0;
        onThr = (long long)(fs * 0.02); offThr = (long long)(fs * 0.5);
    }
    double hring(const std::vector<double>& v, long long t) const {
        long long back = idx - t;
        if (back < 0 || back >= (long long)v.size()) return 0;
        int p = hp - 1 - (int)back; while (p < 0) p += (int)v.size();
        return v[p];
    }
    double atI(long long t) const { return hring(hi, t); }
    double atQ(long long t) const { return hring(hq, t); }
    double mag2(long long t) const { double a = atI(t), b = atQ(t); return a*a + b*b; }
    void uartBit(int b) {
        if (ustate == 0) { if (!b) { ustate = 1; sh = 0; nbits = 0; } }
        else if (ustate == 1) { sh |= (uint8_t)(b << nbits); if (++nbits == 8) ustate = 2; }
        else { if (b) out.push_back(sh); ustate = b ? 0 : 1; sh = 0; nbits = 0; }
    }
    void push(float x) {
        if (os == 2) { pushOne((float)((prevX + x) * 0.5)); prevX = x; }
        pushOne(x);
    }
    void pushOne(float x) {
        double c = std::cos(ph), s = std::sin(ph);
        ph += inc; if (ph >= PI2) ph -= PI2;
        double i = x * c, q = -x * s;                    // mix to complex baseband
        si += i - bi[pos]; sq += q - bq[pos];
        bi[pos] = i; bq[pos] = q; if (++pos == N) pos = 0;
        hi[hp] = si; hq[hp] = sq; if (++hp == (int)hi.size()) hp = 0;
        level = si * si + sq * sq;
        peak = std::max(level, peak * 0.99995);
        double thr = std::max(peak * 0.06, (double)N * N * 1e-5);
        if (level > thr) { offCnt = 0; if (++onCnt > onThr) carrier = true; }
        else             { onCnt = 0; if (++offCnt > offThr) carrier = false; }
        if (carrier && !wasCarrier) { ustate = 0; nbits = 0; }
        wasCarrier = carrier;

        long long lateOff = N / 4;
        if (idx >= (long long)llround(strobe) + lateOff) {
            long long st = (long long)llround(strobe);
            // early-late on |boxcar|: peaks when window == one symbol
            double e = mag2(st + lateOff) - mag2(st - lateOff), mid = mag2(st);
            if      (e >  0.02 * mid) strobe += 1;
            else if (e < -0.02 * mid) strobe -= 1;
            st = (long long)llround(strobe);
            double mi = atI(st), mq = atQ(st);
            if (!havePrev) { pi_ = mi; pq_ = mq; havePrev = true; }
            else {
                double re = mi * pi_ + mq * pq_, im = mq * pi_ - mi * pq_;
                double ang = std::atan2(im, re); if (ang < 0) ang += PI2;
                int k = (int)llround(ang / (PI / 2)) & 3;
                static const int invK[4] = { 1, 0, 2, 3 };
                int d = invK[k];
                if (carrier) { uartBit((d >> 1) & 1); uartBit(d & 1); }
                pi_ = mi; pq_ = mq;
            }
            strobe += spb;
        }
        ++idx;
    }
};

// ---- DTMF dialer (',' = 1 s pause) -----------------------------------------
struct DtmfTx {
    double fs = 8000, ph1 = 0, ph2 = 0, i1 = 0, i2 = 0, gain = 0.30;
    std::string digits; size_t pos = 0; long long rem = 0, gap = 0;
    void config(double fs_) { fs = fs_; }
    void dial(const std::string& d) { digits += d; }
    bool busy() const { return pos < digits.size() || rem > 0 || gap > 0; }
    static bool freqs(char d, double& f1, double& f2) {
        static const double R[4] = {697,770,852,941}, C[4] = {1209,1336,1477,1633};
        const char* rows = "123A456B789C*0#D";
        const char* p = strchr(rows, d); if (!p) return false;
        int idx = (int)(p - rows); f1 = R[idx / 4]; f2 = C[idx % 4]; return true;
    }
    void render(float* out, int n) {
        for (int i = 0; i < n; ++i) {
            if (rem > 0) {
                ph1 += i1; if (ph1 >= PI2) ph1 -= PI2;
                ph2 += i2; if (ph2 >= PI2) ph2 -= PI2;
                out[i] = (float)(gain * (std::sin(ph1) + std::sin(ph2))); --rem;
            } else if (gap > 0) { out[i] = 0; --gap; }
            else {
                double f1, f2;
                if (pos < digits.size() && digits[pos] == ',') {
                    gap = (long long)(fs * 1.0); ++pos; out[i] = 0; continue;
                }
                while (pos < digits.size() && !freqs(digits[pos], f1, f2)) ++pos;
                if (pos < digits.size()) {
                    i1 = PI2 * f1 / fs; i2 = PI2 * f2 / fs;
                    rem = (long long)(fs * 0.10); gap = (long long)(fs * 0.07); ++pos;
                    --i; continue;
                }
                out[i] = 0;
            }
        }
    }
};

// ---- tone presence detector (2100 answer tone, 440+480 ringback) -----------
struct ToneDet {
    BoxIQ tone; int N = 1, pos = 0; double esum = 0; std::vector<double> eb;
    long long onCnt = 0, sustain = 1;
    void config(double fs, double freq, double winMs, double sustainMs) {
        N = std::max(8, (int)(fs * winMs / 1000.0));
        tone.config(fs, freq, N); eb.assign(N, 0.0); pos = 0; esum = 0;
        sustain = (long long)(fs * sustainMs / 1000.0); onCnt = 0;
    }
    bool push(float x) {
        double m2 = tone.push(x);
        double e = x * (double)x;
        esum += e - eb[pos]; eb[pos] = e; if (++pos == N) pos = 0;
        bool p = (m2 > 0.45 * esum * N / 2.0) && (m2 > (double)N * N * 2.5e-5);
        onCnt = p ? onCnt + 1 : 0;
        return onCnt >= sustain;
    }
};

// ---- mode table -------------------------------------------------------------
struct FskPair { double mark, space; int baud; };
struct ModeDef {
    const char* name; int kind;            // 0 = FSK, 1 = DPSK
    FskPair orig, ans;                     // TX params per role (RX = other)
    double fcOrig, fcAns;                  // DPSK carriers
    double hpOrig, hpAns;                  // RX highpass Hz per role (0 = off)
    const char* connect;
};
static const ModeDef MODES[] = {
    { "BELL103", 0, {1270,1070,300}, {2225,2025,300},    0,    0, 0,   0, "CONNECT 300" },
    { "V21",     0, { 980,1180,300}, {1650,1850,300},    0,    0, 0,   0, "CONNECT 300" },
    { "V23",     0, { 390, 450, 75}, {1300,2100,1200},   0,    0, 800, 0, "CONNECT 1200/75" },
    { "BELL202", 0, {1200,2200,1200},{1200,2200,1200},   0,    0, 0,   0, "CONNECT 1200" },
    { "V22",     1, {0,0,0}, {0,0,0},                1200, 2400, 0,   0, "CONNECT 1200" },
};
static const int NMODES = (int)(sizeof(MODES) / sizeof(MODES[0]));
static int modeIndex(const std::string& n) {
    for (int i = 0; i < NMODES; ++i) if (n == MODES[i].name) return i;
    return -1;
}

// ---- headless full-duplex loopback test (--selftest) ------------------------
static uint32_t lcg(uint32_t& s) { s = s * 1664525u + 1013904223u; return s; }
static double urand(uint32_t& s) { return (lcg(s) >> 8) / 16777216.0; }
static bool payFound(const std::deque<uint8_t>& h, const std::vector<uint8_t>& p) {
    if (h.size() < p.size()) return false;
    for (size_t off = 0; off + p.size() <= h.size(); ++off) {
        bool ok = true;
        for (size_t i = 0; i < p.size(); ++i) if (h[off + i] != p[i]) { ok = false; break; }
        if (ok) return true;
    }
    return false;
}
struct TestOutcome { bool ok; int gotA, gotB, want; };
static TestOutcome duplexTest(int mi, double fs, double noise, int delaySamples) {
    const ModeDef& M = MODES[mi];
    FskTx  ftxO, ftxA;  FskRx  frxO, frxA;
    DpskTx dtxO, dtxA;  DpskRx drxO, drxA;
    if (M.kind == 0) {
        ftxO.config(fs, M.orig.mark, M.orig.space, M.orig.baud, 0.30);
        ftxA.config(fs, M.ans.mark,  M.ans.space,  M.ans.baud,  0.30);
        frxO.config(fs, M.ans.mark,  M.ans.space,  M.ans.baud, M.hpOrig);
        frxA.config(fs, M.orig.mark, M.orig.space, M.orig.baud, M.hpAns);
    } else {
        dtxO.config(fs, M.fcOrig, 0.30); dtxA.config(fs, M.fcAns, 0.30);
        drxO.config(fs, M.fcAns);        drxA.config(fs, M.fcOrig);
    }
    std::vector<uint8_t> payA, payB;
    for (int i = 0; i < 96; ++i) { payA.push_back((uint8_t)(i * 7 + 3)); payB.push_back((uint8_t)(i * 11 + 5)); }
    const char* msg = "The quick brown fox jumps over the lazy dog 0123456789";
    for (const char* p = msg; *p; ++p) { payA.push_back((uint8_t)*p); payB.push_back((uint8_t)*p); }
    std::vector<float> dly((size_t)delaySamples + 1, 0.f);
    size_t dpos = 0; uint32_t rng = 12345;
    long long total = (long long)(fs * 40), warm = (long long)(fs * 0.3);
    bool queued = false, doneA = false, doneB = false;
    std::deque<uint8_t> gotA, gotB;
    bool hd = (std::string(M.name) == "BELL202");
    for (long long t = 0; t < total; ++t) {
        if (t == warm && !queued) {
            queued = true;
            for (int i = 0; i < 16; ++i) {               // training preamble
                if (M.kind == 0) { ftxO.uart.send(0); ftxA.uart.send(0); }
                else             { dtxO.uart.send(0); dtxA.uart.send(0); }
            }
            for (size_t i = 0; i < payA.size(); ++i) {
                if (M.kind == 0) { ftxO.uart.send(payA[i]); ftxA.uart.send(payB[i]); }
                else             { dtxO.uart.send(payA[i]); dtxA.uart.send(payB[i]); }
            }
        }
        if (queued && (t % 1024) == 0) {
            doneA = payFound(gotA, payB); doneB = payFound(gotB, payA);
            if (doneA && doneB) break;
        }
        float a = 0, b = 0;
        bool phase1 = !doneB;
        if (M.kind == 0) {
            if (!hd) { ftxO.render(&a, 1); ftxA.render(&b, 1); }
            else if (queued && phase1) ftxO.render(&a, 1);
            else if (queued)           ftxA.render(&b, 1);
        } else { dtxO.render(&a, 1); dtxA.render(&b, 1); }
        dly[dpos] = a; dpos = (dpos + 1) % dly.size();
        float mix = dly[dpos] + b + (float)(noise * (urand(rng) - 0.5) * 3.46);
        if (M.kind == 0) {
            frxO.push(mix); frxA.push(mix);
            while (!frxO.uart.out.empty()) { uint8_t c = frxO.uart.out.front(); frxO.uart.out.pop_front();
                if (!hd || !phase1) gotA.push_back(c); }
            while (!frxA.uart.out.empty()) { uint8_t c = frxA.uart.out.front(); frxA.uart.out.pop_front();
                if (!hd || phase1) gotB.push_back(c); }
        } else {
            drxO.push(mix); drxA.push(mix);
            while (!drxO.out.empty()) { gotA.push_back(drxO.out.front()); drxO.out.pop_front(); }
            while (!drxA.out.empty()) { gotB.push_back(drxA.out.front()); drxA.out.pop_front(); }
        }
    }
    TestOutcome r;
    r.want = (int)payA.size();
    r.gotA = (int)gotA.size(); r.gotB = (int)gotB.size();
    r.ok = payFound(gotA, payB) && payFound(gotB, payA);
    return r;
}
static int selfTest() {
    int fails = 0;
    for (int mi = 0; mi < NMODES; ++mi) {
        int maxBaud = std::max(MODES[mi].orig.baud, MODES[mi].ans.baud);
        if (MODES[mi].kind == 1) maxBaud = 1200;
        const double hi[] = { 48000, 44100, 16000 };     // 1200 baud needs >=16k
        const double lo[] = { 8000, 48000, 44100 };      // 300 baud is happy at 8k
        const double* rates = (maxBaud >= 1200) ? hi : lo;
        for (int r = 0; r < 3; ++r) {
            TestOutcome o = duplexTest(mi, rates[r], 0.01, 7);
            std::printf("selftest %-8s fs=%5.0f  rxO=%3d rxA=%3d want=%d  %s\n",
                        MODES[mi].name, rates[r], o.gotA, o.gotB, o.want, o.ok ? "PASS" : "FAIL");
            if (!o.ok) ++fails;
        }
    }
    std::printf("selftest: %s\n", fails ? "FAILURES" : "all passed");
    return fails;
}

// ============================================================================
//  SECTION 2: Qt glue -- audio I/O, engine state machine, AT-command DTE
// ============================================================================
#ifndef MODEM_NO_QT

#include <QCoreApplication>
#include <QCommandLineParser>
#include <QAudioFormat>
#include <QAudioDeviceInfo>
#include <QAudioInput>
#include <QAudioOutput>
#include <QIODevice>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTimer>
#include <QElapsedTimer>
#include <QMutex>
#include <QMutexLocker>
#include <QByteArray>
#include <QString>
#include <QtGlobal>
#ifdef Q_OS_UNIX
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#endif

// ---- Engine: DSP chains + call state machine; audio threads call in/out ----
class Engine {
public:
    QMutex mx;
    int modeIdx = 0, role = 0;               // role 0 = originate, 1 = answer
    double gain = 0.6, fsOut = 48000, fsIn = 48000;
    enum St { IDLE, DIALING, WAIT_ANS, ORIG_WAIT, ANS_TONE, ANS_WAIT, ONLINE };
    St st = IDLE;
    enum { EV_CONNECT = 1, EV_NOCARRIER, EV_RING };

    FskTx ftx; DpskTx dtx; FskRx frx; DpskRx drx;
    DtmfTx dtmf; ToneDet ansDet, ringA, ringB;
    double atPh = 0, atInc = 0; long long atRem = 0;
    bool txCarrier = false;
    long long waitCnt = 0, txIdleCnt = 0, ringHold = 0, ringGap = 0;
    bool ringLatch = false; int ringCount = 0, s0 = 0;
    std::deque<uint8_t> rxQ; std::deque<int> evQ;
    std::string connectMsg;

    bool isHD() const { return std::string(MODES[modeIdx].name) == "BELL202"; }
    UartTx& txUart() { return MODES[modeIdx].kind == 0 ? ftx.uart : dtx.uart; }
    bool carrierNow() { return MODES[modeIdx].kind == 0 ? frx.carrier : drx.carrier; }
    bool txBusy() { return txIdleCnt < (long long)(fsOut * 0.2); }

    void configure() {                       // mx held
        const ModeDef& M = MODES[modeIdx];
        const FskPair& txp = role ? M.ans : M.orig;
        const FskPair& rxp = role ? M.orig : M.ans;
        double hp = role ? M.hpAns : M.hpOrig;
        if (M.kind == 0) {
            ftx.config(fsOut, txp.mark, txp.space, txp.baud, gain);
            frx.config(fsIn, rxp.mark, rxp.space, rxp.baud, hp);
        } else {
            dtx.config(fsOut, role ? M.fcAns : M.fcOrig, gain);
            drx.config(fsIn, role ? M.fcOrig : M.fcAns);
        }
        dtmf.config(fsOut);
        ansDet.config(fsIn, 2100, 20, 300);
        ringA.config(fsIn, 440, 50, 900);
        ringB.config(fsIn, 480, 50, 900);
        atInc = PI2 * 2100.0 / fsOut;
        txIdleCnt = (long long)(fsOut * 10);
    }
    void renderTx(float* out, int n) {
        if (MODES[modeIdx].kind == 0) ftx.render(out, n); else dtx.render(out, n);
    }
    void online() {                          // mx held
        st = ONLINE; txCarrier = true; waitCnt = 0;
        for (int i = 0; i < 16; ++i) txUart().send(0);   // training preamble
        connectMsg = MODES[modeIdx].connect;
        evQ.push_back(EV_CONNECT);
    }
    void fail() {                            // mx held
        st = IDLE; txCarrier = false; ringCount = 0;
        evQ.push_back(EV_NOCARRIER);
    }
    void hangupInternal(bool ev) {           // mx held
        bool was = (st != IDLE);
        st = IDLE; txCarrier = false; ringCount = 0;
        if (was && ev) evQ.push_back(EV_NOCARRIER);
    }
    void answerInternal() {                  // mx held
        role = 1; configure(); ringCount = 0;
        if (std::string(MODES[modeIdx].name) == "BELL103") {
            txCarrier = true; st = ANS_WAIT; waitCnt = 0;   // 2225 mark IS the tone
        } else if (isHD()) {
            txCarrier = true; txIdleCnt = -(long long)(fsOut * 0.6);
            st = ANS_WAIT; waitCnt = 0;
        } else {
            st = ANS_TONE; atRem = (long long)(fsOut * 2.0); atPh = 0;
        }
    }

    // -- audio output thread --
    void render(float* out, int n) {
        QMutexLocker L(&mx);
        switch (st) {
        case DIALING:
            dtmf.render(out, n);
            if (!dtmf.busy()) { st = WAIT_ANS; waitCnt = 0; }
            break;
        case ANS_TONE:
            for (int i = 0; i < n; ++i) {
                atPh += atInc; if (atPh >= PI2) atPh -= PI2;
                out[i] = (float)(gain * std::sin(atPh));
            }
            atRem -= n;
            if (atRem <= 0) { txCarrier = true; st = ANS_WAIT; waitCnt = 0; }
            break;
        case ORIG_WAIT: case ANS_WAIT: case ONLINE:
            if (!txCarrier) { std::memset(out, 0, n * sizeof(float)); break; }
            if (isHD()) {                    // half duplex: key only for data
                if (!txUart().idle()) txIdleCnt = 0; else txIdleCnt += n;
                if (txIdleCnt < (long long)(fsOut * 0.15)) renderTx(out, n);
                else std::memset(out, 0, n * sizeof(float));
            } else renderTx(out, n);
            break;
        default:
            std::memset(out, 0, n * sizeof(float));
        }
    }

    // -- audio input thread --
    void capture(const float* in, int n) {
        QMutexLocker L(&mx);
        const ModeDef& M = MODES[modeIdx];
        for (int i = 0; i < n; ++i) {
            float x = in[i];
            if (M.kind == 0) frx.push(x); else drx.push(x);
            bool at = ansDet.push(x);
            bool r1 = ringA.push(x), r2 = ringB.push(x);
            switch (st) {
            case WAIT_ANS:
                if (at || (!isHD() && carrierNow())) {
                    txCarrier = !isHD(); st = ORIG_WAIT; waitCnt = 0;
                } else if (++waitCnt > (long long)(fsIn * 35)) fail();
                break;
            case ORIG_WAIT:
                if (carrierNow()) online();
                else if (++waitCnt > (long long)(fsIn * 25)) fail();
                break;
            case ANS_WAIT:
                if (isHD()) { if (!txBusy()) online(); }
                else if (carrierNow()) online();
                if (st == ANS_WAIT && ++waitCnt > (long long)(fsIn * 40)) fail();
                break;
            case ONLINE:
                if (!isHD() && !carrierNow()) hangupInternal(true);
                break;
            case IDLE:
                if (r1 && r2) {
                    ringGap = 0;
                    if (++ringHold > (long long)(fsIn * 1.0) && !ringLatch) {
                        ringLatch = true; ++ringCount; evQ.push_back(EV_RING);
                        if (s0 > 0 && ringCount >= s0) answerInternal();
                    }
                } else {
                    ringHold = 0;
                    if (++ringGap > (long long)(fsIn * 1.5)) ringLatch = false;
                }
                break;
            default: break;
            }
        }
        std::deque<uint8_t>& src = (M.kind == 0) ? frx.uart.out : drx.out;
        while (!src.empty()) {
            uint8_t c = src.front(); src.pop_front();
            if (st == ONLINE && !(isHD() && txBusy()) && rxQ.size() < 65536)
                rxQ.push_back(c);
        }
    }

    // -- Qt main thread (AT layer) --
    bool setMode(int i) {
        QMutexLocker L(&mx);
        if (st != IDLE || i < 0 || i >= NMODES) return false;
        modeIdx = i; configure(); return true;
    }
    bool dial(const std::string& digits) {
        QMutexLocker L(&mx);
        if (st != IDLE) return false;
        role = 0; configure(); ringCount = 0;
        if (digits.empty()) { txCarrier = !isHD(); st = ORIG_WAIT; waitCnt = 0; }
        else { dtmf.dial(digits); st = DIALING; }
        return true;
    }
    bool answer() { QMutexLocker L(&mx); if (st != IDLE) return false; answerInternal(); return true; }
    void hangup() { QMutexLocker L(&mx); hangupInternal(false); }
    bool ato() { QMutexLocker L(&mx); return st == ONLINE; }
    void pushTx(const QByteArray& b) {
        QMutexLocker L(&mx);
        if (st != ONLINE) return;
        for (int i = 0; i < b.size(); ++i) txUart().send((uint8_t)b[i]);
    }
    size_t txPending() { QMutexLocker L(&mx); return txUart().pending(); }
    QByteArray takeRx() {
        QMutexLocker L(&mx);
        QByteArray b; b.reserve((int)rxQ.size());
        while (!rxQ.empty()) { b.append((char)rxQ.front()); rxQ.pop_front(); }
        return b;
    }
    std::vector<int> takeEvents() {
        QMutexLocker L(&mx);
        std::vector<int> v(evQ.begin(), evQ.end()); evQ.clear(); return v;
    }
    QString connectString() { QMutexLocker L(&mx); return QString::fromStdString(connectMsg); }
    void setGain(double g) { QMutexLocker L(&mx); gain = g; ftx.gain = g; dtx.gain = g; }
    void setS0(int n) { QMutexLocker L(&mx); s0 = n; }
    QString level() {
        QMutexLocker L(&mx);
        double e = MODES[modeIdx].kind == 0 ? frx.energy : drx.level;
        double n2 = MODES[modeIdx].kind == 0 ? (double)frx.N * frx.N : (double)drx.N * drx.N;
        double db = 10.0 * std::log10(e / (n2 / 4.0) + 1e-12);
        return QString("+LVL: %1 dB  carrier:%2  state:%3")
            .arg(db, 0, 'f', 1).arg(carrierNow() ? 1 : 0).arg((int)st);
    }
};

// ---- QIODevice bridges: QAudioOutput pulls, QAudioInput pushes --------------
class AudioOutDev : public QIODevice {
public:
    Engine* eng; int ch; std::vector<float> mono;
    AudioOutDev(Engine* e, int c) : eng(e), ch(c) { open(QIODevice::ReadOnly | QIODevice::Unbuffered); }
    bool isSequential() const override { return true; }
    qint64 readData(char* data, qint64 maxlen) override {
        qint64 frames = maxlen / (2 * ch);
        if (frames <= 0) return 0;
        mono.resize((size_t)frames);
        eng->render(mono.data(), (int)frames);
        int16_t* o = reinterpret_cast<int16_t*>(data);
        for (qint64 i = 0; i < frames; ++i) {
            float v = std::max(-1.0f, std::min(1.0f, mono[(size_t)i]));
            int16_t s = (int16_t)lrintf(v * 32767.0f);
            for (int c = 0; c < ch; ++c) o[i * ch + c] = s;
        }
        return frames * 2 * ch;
    }
    qint64 writeData(const char*, qint64) override { return 0; }
};
class AudioInDev : public QIODevice {
public:
    Engine* eng; int ch; std::vector<float> mono;
    AudioInDev(Engine* e, int c) : eng(e), ch(c) { open(QIODevice::WriteOnly | QIODevice::Unbuffered); }
    bool isSequential() const override { return true; }
    qint64 readData(char*, qint64) override { return 0; }
    qint64 writeData(const char* data, qint64 len) override {
        qint64 frames = len / (2 * ch);
        if (frames <= 0) return len;
        mono.resize((size_t)frames);
        const int16_t* p = reinterpret_cast<const int16_t*>(data);
        for (qint64 i = 0; i < frames; ++i) {
            float acc = 0;
            for (int c = 0; c < ch; ++c) acc += p[i * ch + c];
            mono[(size_t)i] = acc / (ch * 32768.0f);
        }
        eng->capture(mono.data(), (int)frames);
        return len;
    }
};

// ---- DTE: AT parser + TCP "serial port" + optional stdin terminal -----------
class Dte {
public:
    Engine* eng = nullptr;
    QTcpServer* srv = nullptr; QTcpSocket* cli = nullptr;
    QTimer* timer = nullptr; QElapsedTimer clk;
    bool term = false, echo = true, quiet = false, numeric = false, online = false;
    QByteArray line;
    qint64 lastData = 0, lastPlus = 0; int plus = 0;

    void start(quint16 port) {
        clk.start();
        if (port) {
            srv = new QTcpServer();
            if (!srv->listen(QHostAddress::LocalHost, port))
                qWarning("cannot listen on port %u", (unsigned)port);
        }
        timer = new QTimer();
        QObject::connect(timer, &QTimer::timeout, [this]() { pump(); });
        timer->start(20);
    }
    void out(const QByteArray& b) {
        if (cli && cli->state() == QAbstractSocket::ConnectedState) cli->write(b);
        else { fwrite(b.constData(), 1, (size_t)b.size(), stdout); fflush(stdout); }
    }
    void result(int code, const char* text) {
        if (quiet) return;
        if (numeric) out(QByteArray::number(code) + "\r\n");
        else out(QByteArray(text) + "\r\n");
    }
    void dropClient() {
        if (!cli) return;
        if (online) { eng->hangup(); online = false; plus = 0; }
        cli->deleteLater(); cli = nullptr;
    }
    void flushPlus() {
        if (plus > 0) { eng->pushTx(QByteArray(plus, '+')); lastData = clk.elapsed(); plus = 0; }
    }
    void fromDte(const QByteArray& b) {
        qint64 now = clk.elapsed();
        for (int i = 0; i < b.size(); ++i) {
            char c = b[i];
            if (online) {
                if (c == '+') {                          // TIES escape (+++)
                    if (plus == 0) {
                        if (now - lastData >= 1000) { plus = 1; lastPlus = now; }
                        else { eng->pushTx(QByteArray(1, '+')); lastData = now; }
                    } else if (now - lastPlus <= 400) { ++plus; lastPlus = now; }
                    else { flushPlus(); eng->pushTx(QByteArray(1, '+')); lastData = now; }
                } else { flushPlus(); eng->pushTx(QByteArray(1, c)); lastData = now; }
            } else {
                if (echo) out(QByteArray(1, c));
                if (c == '\r' || c == '\n') {
                    if (!line.isEmpty()) { handleLine(line); line.clear(); }
                } else if (c == 8 || c == 127) { if (!line.isEmpty()) line.chop(1); }
                else line.append(c);
                if (line.size() > 256) line.clear();
            }
        }
    }
    void pump() {
        qint64 now = clk.elapsed();
        if (srv) while (srv->hasPendingConnections()) {
            QTcpSocket* s = srv->nextPendingConnection();
            dropClient();
            cli = s; cli->setReadBufferSize(65536);
        }
        if (cli && cli->state() != QAbstractSocket::ConnectedState) dropClient();
        std::vector<int> evs = eng->takeEvents();
        for (size_t i = 0; i < evs.size(); ++i) {
            if (evs[i] == Engine::EV_CONNECT) { online = true; result(1, eng->connectString().toUtf8().constData()); }
            else if (evs[i] == Engine::EV_NOCARRIER) { online = false; plus = 0; result(3, "NO CARRIER"); }
            else if (evs[i] == Engine::EV_RING) result(2, "RING");
        }
        QByteArray rx = eng->takeRx();
        if (!rx.isEmpty() && online) { out(rx); lastData = now; }
        if (cli) {                                       // TCP backpressure
            while (cli->bytesAvailable() > 0 && eng->txPending() < 4096)
                fromDte(cli->read(qMin<qint64>(cli->bytesAvailable(), 1024)));
        }
#ifdef Q_OS_UNIX
        if (term) {
            char buf[256]; ssize_t r;
            while ((r = ::read(0, buf, sizeof buf)) > 0) fromDte(QByteArray(buf, (int)r));
        }
#endif
        if (online && plus >= 3 && now - lastPlus >= 1000) {
            online = false; plus = 0; result(0, "OK");   // escaped to command mode
        }
    }

    void handleLine(const QByteArray& raw) {
        QByteArray s = raw.trimmed().toUpper();
        if (s == "AT") { result(0, "OK"); return; }
        if (!s.startsWith("AT")) { result(4, "ERROR"); return; }
        int i = 2; bool ok = true, done = false;
        auto digit = [&](int& j) -> int {
            if (j < s.size() && s[j] >= '0' && s[j] <= '9') return s[j++] - '0';
            return 0;
        };
        while (i < s.size() && ok && !done) {
            char c = s[i];
            if (c == ' ') { ++i; continue; }
            switch (c) {
            case 'Z':
                eng->hangup(); echo = true; quiet = false; numeric = false; eng->setS0(0); ++i;
                break;
            case '&': {
                if (i + 1 >= s.size()) { ok = false; break; }
                char d = s[i + 1];
                if (d == 'F') { eng->hangup(); echo = true; quiet = false; numeric = false; eng->setS0(0); i += 2; }
                else if (d == 'K' || d == 'C' || d == 'D') { i += 2; digit(i); }
                else ok = false;
                break;
            }
            case 'I':
                out("softmodem 1.0 -- Qt 5.12 sound-card telephone modem\r\n"
                    "modes: BELL103 V21 V23 BELL202 V22 (AT+MODE=xxx)\r\n");
                ++i; done = true; result(0, "OK");
                break;
            case 'E': echo = (digit(++i) != 0); break;
            case 'V': numeric = (digit(++i) == 0); break;
            case 'Q': quiet = (digit(++i) != 0); break;
            case 'X': case 'M': case 'L': digit(++i); break;
            case 'B': {
                int d = digit(++i);
                if (!eng->setMode(modeIndex(d == 0 ? "V21" : "BELL103"))) ok = false;
                break;
            }
            case 'H': digit(++i); eng->hangup(); done = true; result(0, "OK"); break;
            case 'A': if (eng->answer()) done = true; else ok = false; ++i; break;
            case 'O':
                ++i;
                if (eng->ato()) { online = true; result(1, eng->connectString().toUtf8().constData()); }
                else result(3, "NO CARRIER");
                done = true; break;
            case 'D': {
                ++i;
                if (i < s.size() && (s[i] == 'T' || s[i] == 'P')) ++i;  // pulse dials as tone
                QByteArray num;
                while (i < s.size() && (strchr("0123456789*#ABCD,", s[i]) || s[i] == ' ')) {
                    if (s[i] != ' ') num.append(s[i]);
                    ++i;
                }
                if (eng->dial(std::string(num.constData()))) done = true; else ok = false;
                break;
            }
            case 'S': {
                ++i; int reg = 0;
                while (i < s.size() && s[i] >= '0' && s[i] <= '9') { reg = reg * 10 + (s[i] - '0'); ++i; }
                if (i < s.size() && s[i] == '=') {
                    ++i; int v = 0;
                    while (i < s.size() && s[i] >= '0' && s[i] <= '9') { v = v * 10 + (s[i] - '0'); ++i; }
                    if (reg == 0) eng->setS0(v);
                } else if (i < s.size() && s[i] == '?') { ++i; out("000\r\n"); }
                else ok = false;
                break;
            }
            case '+': {
                QByteArray ext = s.mid(i); i = s.size();
                ok = handleExt(ext);
                if (ok) { done = true; result(0, "OK"); }
                break;
            }
            default: ok = false;
            }
        }
        if (!ok) result(4, "ERROR");
        else if (!done) result(0, "OK");
    }
    bool handleExt(const QByteArray& ext) {
        int eq = ext.indexOf('='), q = ext.indexOf('?');
        QByteArray name = ext.mid(1, (eq > 0 ? eq : (q > 0 ? q : ext.size())) - 1);
        QByteArray val = eq > 0 ? ext.mid(eq + 1) : QByteArray();
        if (name == "MODE") {
            if (val == "?") {
                QByteArray l;
                for (int i = 0; i < NMODES; ++i) { l += MODES[i].name; l += ' '; }
                out("+MODE: " + l + "\r\n");
                return true;
            }
            if (eq < 0) { out("+MODE: " + QByteArray(MODES[eng->modeIdx].name) + "\r\n"); return true; }
            int mi = modeIndex(std::string(val.constData()));
            return mi >= 0 && eng->setMode(mi);
        }
        if (name == "GAIN") {
            if (eq > 0) {
                bool okc = false; double g = val.toDouble(&okc);
                if (!okc || g < 0.05 || g > 1.0) return false;
                eng->setGain(g); return true;
            }
            out(QByteArray("+GAIN: ") + QByteArray::number(eng->gain, 'f', 2) + "\r\n");
            return true;
        }
        if (name == "LVL") { out(eng->level().toUtf8() + "\r\n"); return true; }
        if (name == "FS") {
            out(QString("+FS: out %1 in %2\r\n").arg(eng->fsOut).arg(eng->fsIn).toUtf8());
            return true;
        }
        return false;
    }
};

// ---- audio setup helpers -----------------------------------------------------
static QAudioFormat pickFormat(const QAudioDeviceInfo& dev, int pref) {
    const int rates[] = { pref, 48000, 44100, 16000, 8000 };
    for (int i = 0; i < 5; ++i) {
        QAudioFormat f;
        f.setCodec("audio/pcm"); f.setSampleRate(rates[i]);
        f.setChannelCount(1); f.setSampleSize(16);
        f.setSampleType(QAudioFormat::SignedInt);
        f.setByteOrder(QAudioFormat::LittleEndian);
        if (dev.isFormatSupported(f)) return f;
    }
    QAudioFormat f;
    f.setCodec("audio/pcm"); f.setSampleRate(pref);
    f.setChannelCount(1); f.setSampleSize(16);
    f.setSampleType(QAudioFormat::SignedInt);
    f.setByteOrder(QAudioFormat::LittleEndian);
    return dev.nearestFormat(f);
}
static QAudioDeviceInfo pickDevice(QAudio::Mode m, const QString& sel) {
    QList<QAudioDeviceInfo> devs = QAudioDeviceInfo::availableDevices(m);
    if (devs.isEmpty()) return QAudioDeviceInfo();
    QAudioDeviceInfo def = (m == QAudio::AudioInput)
        ? QAudioDeviceInfo::defaultInputDevice()
        : QAudioDeviceInfo::defaultOutputDevice();
    if (sel.isEmpty()) return def;
    bool isNum = false; int idx = sel.toInt(&isNum);
    if (isNum && idx >= 0 && idx < devs.size()) return devs[idx];
    for (int i = 0; i < devs.size(); ++i)
        if (devs[i].deviceName().contains(sel, Qt::CaseInsensitive)) return devs[i];
    qWarning("device '%s' not found, using default", qPrintable(sel));
    return def;
}

#ifdef Q_OS_UNIX
static termios g_oldTio; static bool g_raw = false; static int g_oldFl = 0;
static void restoreTty() {
    if (g_raw) { tcsetattr(0, TCSANOW, &g_oldTio); fcntl(0, F_SETFL, g_oldFl); }
}
#endif

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QCoreApplication::setApplicationName("softmodem");
    QCommandLineParser p;
    p.setApplicationDescription("Sound-card telephone modem (Bell103/V21/V23/Bell202/V22). "
                                "The TCP port acts as the serial port; AT commands dial/answer.");
    p.addHelpOption();
    QCommandLineOption oMode("mode", "BELL103|V21|V23|BELL202|V22", "MODE", "BELL103");
    QCommandLineOption oTcp("tcp", "TCP serial-bridge port, 0=off", "PORT", "6500");
    QCommandLineOption oTerm("term", "stdin/stdout is the serial port (POSIX only)");
    QCommandLineOption oIn("in", "input device index or name substring", "DEV");
    QCommandLineOption oOut("out", "output device index or name substring", "DEV");
    QCommandLineOption oRate("rate", "preferred sample rate", "HZ", "48000");
    QCommandLineOption oGain("gain", "TX gain 0.05..1.0", "G", "0.6");
    QCommandLineOption oSelf("selftest", "run DSP loopback tests (no audio) and exit");
    QCommandLineOption oList("list", "list audio devices and exit");
    p.addOption(oMode); p.addOption(oTcp); p.addOption(oTerm); p.addOption(oIn);
    p.addOption(oOut); p.addOption(oRate); p.addOption(oGain); p.addOption(oSelf); p.addOption(oList);
    p.process(app);

    if (p.isSet(oSelf)) return selfTest() ? 1 : 0;

    QList<QAudioDeviceInfo> ins = QAudioDeviceInfo::availableDevices(QAudio::AudioInput);
    QList<QAudioDeviceInfo> outs = QAudioDeviceInfo::availableDevices(QAudio::AudioOutput);
    if (p.isSet(oList)) {
        std::printf("INPUT devices:\n");
        for (int i = 0; i < ins.size(); ++i) std::printf("  [%d] %s\n", i, qPrintable(ins[i].deviceName()));
        std::printf("OUTPUT devices:\n");
        for (int i = 0; i < outs.size(); ++i) std::printf("  [%d] %s\n", i, qPrintable(outs[i].deviceName()));
        return 0;
    }
    int mi = modeIndex(p.value(oMode).toUpper().toStdString());
    if (mi < 0) { std::fprintf(stderr, "unknown mode '%s'\n", qPrintable(p.value(oMode))); return 1; }

    QAudioDeviceInfo di = pickDevice(QAudio::AudioInput, p.value(oIn));
    QAudioDeviceInfo do_ = pickDevice(QAudio::AudioOutput, p.value(oOut));
    if (di.isNull() || do_.isNull()) { std::fprintf(stderr, "no audio devices found\n"); return 1; }
    QAudioFormat fi = pickFormat(di, p.value(oRate).toInt());
    QAudioFormat fo = pickFormat(do_, p.value(oRate).toInt());
    if (fi.sampleSize() != 16 || fo.sampleSize() != 16 ||
        fi.codec() != "audio/pcm" || fo.codec() != "audio/pcm") {
        std::fprintf(stderr, "device cannot do 16-bit PCM\n"); return 1;
    }

    static Engine eng;
    eng.modeIdx = mi;
    eng.fsIn = fi.sampleRate(); eng.fsOut = fo.sampleRate();
    eng.gain = qBound(0.05, p.value(oGain).toDouble(), 1.0);
    eng.configure();

    static AudioOutDev aod(&eng, fo.channelCount());
    static AudioInDev aid(&eng, fi.channelCount());
    QAudioOutput ao(fo, nullptr);
    QAudioInput ai(fi, nullptr);
    ao.setBufferSize(fo.sampleRate() / 50 * 2 * fo.channelCount());   // ~20 ms
    ai.setBufferSize(fi.sampleRate() / 50 * 2 * fi.channelCount());
    ao.start(&aod);
    ai.start(&aid);
    if (ao.error() != QAudio::NoError || ai.error() != QAudio::NoError)
        qWarning("audio open problem (out=%d in=%d) -- try --in/--out/--rate", (int)ao.error(), (int)ai.error());

    bool term = p.isSet(oTerm);
#ifdef Q_OS_UNIX
    if (term) {
        tcgetattr(0, &g_oldTio);
        termios t = g_oldTio;
        t.c_lflag &= ~(ICANON | ECHO);
        t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0;
        tcsetattr(0, TCSANOW, &t);
        g_oldFl = fcntl(0, F_GETFL);
        fcntl(0, F_SETFL, g_oldFl | O_NONBLOCK);
        g_raw = true; atexit(restoreTty);
    }
#else
    if (term) qWarning("--term not supported on this OS; use the TCP port");
#endif

    static Dte dte;
    dte.eng = &eng; dte.term = term;
    dte.start((quint16)p.value(oTcp).toUInt());

    std::printf("softmodem: mode=%s  out=%s @%dHz  in=%s @%dHz\n",
                MODES[mi].name, qPrintable(do_.deviceName()), fo.sampleRate(),
                qPrintable(di.deviceName()), fi.sampleRate());
    if (p.value(oTcp).toUInt())
        std::printf("serial bridge: telnet 127.0.0.1 %s  (ATD dial / ATA answer / +++ escape / ATH hangup)\n",
                    qPrintable(p.value(oTcp)));
    if (term) std::printf("terminal mode: type AT commands here.\n");
    std::fflush(stdout);

    return app.exec();
}

#endif // MODEM_NO_QT
