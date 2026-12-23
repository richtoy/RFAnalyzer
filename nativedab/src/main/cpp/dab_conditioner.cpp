/*
 * See dab_conditioner.h.
 * License: GPL-2.0-or-later.
 */
#include "dab_conditioner.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr double PI = 3.14159265358979323846;
constexpr double RATE = 2048000.0;
// Spectra per detection: 0.1 s for the first one, so a scan isn't held up, then 0.5 s.
constexpr int FIRST_FRAMES = 100;
constexpr int FRAMES = 500;
// Half width of the block in bins (768 kHz).
constexpr int BLOCK = 768;
// A line must stand this far above the median of its surroundings (9 dB as power).
constexpr float LINE_RATIO = 8.0f;
// Surroundings: this many bins on each side, without the 3 nearest (the window's skirts).
constexpr int AROUND = 24;
constexpr size_t MAX_NOTCHES = 8;
// Tracking bandwidth of a notch (one-sided, Hz): about a third of one of 1536 subcarriers.
constexpr double NOTCH_HZ = 200.0;
// Samples between frequency corrections of a notch (1 ms).
constexpr int TRACK_LEN = 2048;
constexpr double CUTOFF_HZ = 856000.0;
}

DabConditioner::DabConditioner()
    : fft(kiss_fft_alloc(FFT_N, 0, nullptr, nullptr)), window(FFT_N), block(FFT_N), spectrum(FFT_N), power(FFT_N) {
    for (int i = 0; i < FFT_N; i++) window[i] = (float) (0.5 - 0.5 * std::cos(2 * PI * i / FFT_N));
    // Blackman-windowed sinc, unity gain at DC
    const double fc = CUTOFF_HZ / RATE;
    double v[TAPS], sum = 0;
    for (int i = 0; i < TAPS; i++) {
        const double x = i - (TAPS - 1) / 2.0;
        const double sinc = x == 0 ? 2 * fc : std::sin(2 * PI * fc * x) / (PI * x);
        const double u = (double) i / (TAPS - 1);
        v[i] = sinc * (0.42 - 0.5 * std::cos(2 * PI * u) + 0.08 * std::cos(4 * PI * u));
        sum += v[i];
    }
    for (int i = 0; i < TAPS; i++) taps[i] = (float) (v[i] / sum);
    reset();
}

DabConditioner::~DabConditioner() { kiss_fft_free(fft); }

void DabConditioner::reset() {
    blockLen = 0;
    std::fill(power.begin(), power.end(), 0.0f);
    frames = 0;
    wanted = FIRST_FRAMES;
    notches.clear();
    line.assign(TAPS - 1, Sample(0, 0));
}

std::vector<double> DabConditioner::carriers() const {
    std::vector<double> f;
    for (const Notch &n : notches) f.push_back(n.freq);
    return f;
}

void DabConditioner::Notch::setFreq(double f) {
    freq = f;
    const double w = 2 * PI * f / RATE;
    step = Sample((float) std::cos(w), (float) std::sin(w));
}

void DabConditioner::Notch::run(Sample *x, int32_t count) {
    // Written out in floats: std::complex's operator* checks every product for NaN.
    const float k = (float) (2 * PI * NOTCH_HZ / RATE);
    int32_t i = 0;
    while (i < count) {
        const int32_t end = i + std::min(count - i, TRACK_LEN - n);
        n += end - i;
        float pr = phase.real(), pi = phase.imag(), er = est.real(), ei = est.imag();
        const float sr = step.real(), si = step.imag();
        for (; i < end; i++) {
            const float xr = x[i].real(), xi = x[i].imag();
            er += (xr * pr + xi * pi - er) * k;
            ei += (xi * pr - xr * pi - ei) * k;
            x[i] = Sample(xr - (er * pr - ei * pi), xi - (er * pi + ei * pr));
            const float t = pr * sr - pi * si;
            pi = pr * si + pi * sr;
            pr = t;
        }
        phase = Sample(pr, pi);
        est = Sample(er, ei);
        if (n < TRACK_LEN) return;
        n = 0;
        phase /= std::abs(phase); // keep |phase| = 1 despite rounding
        // the estimate turns at the remaining frequency error: take a part of it out
        if (std::norm(prev) > 0) {
            const double turn = std::arg(est * std::conj(prev));
            setFreq(freq + 0.1 * turn / (2 * PI) * RATE / TRACK_LEN);
        }
        prev = est;
    }
}

void DabConditioner::process(Sample *x, int32_t n) {
    detect(x, n);
    const size_t start = TAPS - 1;
    line.resize(start + n);
    std::copy(x, x + n, line.begin() + start);
    for (Notch &notch : notches) notch.run(line.data() + start, n);

    // The taps are symmetric: folding halves the multiplications. One tap over a short run of
    // samples at a time, which the compiler can vectorise and which stays in the L1 cache.
    constexpr int32_t RUN = 512;
    float acc[2 * RUN];
    const float *in = reinterpret_cast<const float *>(line.data());
    for (int32_t at = 0; at < n; at += RUN) {
        const int32_t m = 2 * std::min(RUN, n - at);
        const float *w = in + 2 * at;
        const float *mid = w + (TAPS - 1);
        for (int32_t i = 0; i < m; i++) acc[i] = mid[i] * taps[TAPS / 2];
        for (int t = 0; t < TAPS / 2; t++) {
            const float c = taps[t];
            const float *a = w + 2 * t, *b = w + 2 * (TAPS - 1 - t);
            for (int32_t i = 0; i < m; i++) acc[i] += (a[i] + b[i]) * c;
        }
        std::copy(acc, acc + m, reinterpret_cast<float *>(x + at));
    }
    std::copy(line.end() - (TAPS - 1), line.end(), line.begin());
}

/** Averages spectra of the (unfiltered) input and updates the notches after [wanted] of them. */
void DabConditioner::detect(const Sample *x, int32_t n) {
    while (n > 0) {
        const int32_t k = std::min(FFT_N - blockLen, n);
        for (int32_t i = 0; i < k; i++) block[blockLen + i] = x[i] * window[blockLen + i];
        blockLen += k;
        x += k;
        n -= k;
        if (blockLen < FFT_N) return;
        blockLen = 0;
        kiss_fft(fft, reinterpret_cast<const kiss_fft_cpx *>(block.data()), reinterpret_cast<kiss_fft_cpx *>(spectrum.data()));
        for (int i = 0; i < FFT_N; i++) power[i] += std::norm(spectrum[i]);
        if (++frames >= wanted) {
            updateNotches();
            std::fill(power.begin(), power.end(), 0.0f);
            frames = 0;
            wanted = FRAMES;
        }
    }
}

void DabConditioner::updateNotches() {
    auto at = [this](int b) { return power[(b + FFT_N) % FFT_N]; };
    std::vector<std::pair<float, double>> found; // (ratio, frequency) of every line in the block
    std::vector<float> near;
    for (int b = -BLOCK; b <= BLOCK; b++) {
        const float p = at(b);
        if (p <= at(b - 1) || p < at(b + 1)) continue;
        near.clear();
        for (int d = 4; d <= AROUND; d++)
            for (int i : {b - d, b + d})
                if (std::abs(i) <= BLOCK) near.push_back(at(i));
        std::nth_element(near.begin(), near.begin() + near.size() / 2, near.end());
        const float ratio = p / std::max(near[near.size() / 2], 1e-20f);
        if (ratio <= LINE_RATIO) continue;
        // Hann window: the amplitude ratio to the larger neighbour gives the position between
        // the bins
        const float l = std::sqrt(at(b - 1)), r = std::sqrt(at(b + 1));
        const float a = std::max(l, r) / std::sqrt(p);
        const double d = std::min(std::max((2 * a - 1) / (1 + a), 0.0f), 0.5f);
        found.emplace_back(ratio, (b + (r > l ? d : -d)) * RATE / FFT_N);
    }
    std::sort(found.begin(), found.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
    for (Notch &n : notches) {
        const bool seen = std::any_of(found.begin(), found.end(), [&](const auto &f) { return std::abs(f.second - n.freq) < 1500; });
        n.missed = seen ? 0 : n.missed + 1;
    }
    notches.erase(std::remove_if(notches.begin(), notches.end(), [](const Notch &n) { return n.missed >= 4; }), notches.end());
    for (const auto &f : found) {
        if (notches.size() >= MAX_NOTCHES) break;
        if (std::all_of(notches.begin(), notches.end(), [&](const Notch &n) { return std::abs(n.freq - f.second) >= 1500; }))
            notches.emplace_back(f.second);
    }
}
