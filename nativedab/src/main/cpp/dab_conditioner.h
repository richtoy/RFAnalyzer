/*
 * Cleans up the DAB channel samples (2.048 MS/s, centred on the ensemble) before they reach the
 * decoder, on Android and Windows alike:
 *
 * 1. Carrier removal. Steady carriers inside the block (clock spurs, the HackRF's own DC offset)
 *    keep the level up during the null symbol, the short silence the decoder uses to find the
 *    start of a frame, so it never locked although the ensemble itself was fine. An averaged
 *    spectrum finds lines that stick out of their surroundings; each one is followed by a narrow
 *    tracking filter and subtracted.
 * 2. Channel filter. A low-pass that keeps the 1.536 MHz wide block and takes out what the
 *    capture holds beside it (the edge of a strong neighbouring block, noise).
 *
 * License: GPL-2.0-or-later.
 */
#pragma once

#include <complex>
#include <cstdint>
#include <vector>

#include "kiss_fft.h"

class DabConditioner {
public:
    using Sample = std::complex<float>;

    DabConditioner();
    ~DabConditioner();
    DabConditioner(const DabConditioner &) = delete;
    DabConditioner &operator=(const DabConditioner &) = delete;

    /** Forgets everything (new channel). */
    void reset();
    /** Cleans [n] samples of [x] in place; the output is delayed by half the filter length. */
    void process(Sample *x, int32_t n);
    /** The carriers being removed (Hz from the block centre). */
    std::vector<double> carriers() const;

private:
    static constexpr int FFT_N = 2048;   // 1 kHz bins, the subcarrier spacing: a flat spectrum
    static constexpr int TAPS = 65;

    /** Follows one carrier: mixes it to 0 Hz, low-passes it to get its amplitude and phase, and
     *  subtracts it again. */
    struct Notch {
        double freq = 0;
        Sample phase{1, 0}, step{1, 0}, est{0, 0}, prev{0, 0};
        int32_t n = 0;
        int32_t missed = 0;              // detections in a row that didn't see the line any more

        explicit Notch(double f) { setFreq(f); }
        void setFreq(double f);
        void run(Sample *x, int32_t count);
    };

    void detect(const Sample *x, int32_t n);
    void updateNotches();

    kiss_fft_cfg fft;
    std::vector<float> window;
    std::vector<Sample> block, spectrum; // input collected for the next spectrum, and its FFT
    std::vector<float> power;            // the sum of the spectra so far
    int blockLen = 0;
    int frames = 0, wanted = 0;
    std::vector<Notch> notches;
    float taps[TAPS];
    std::vector<Sample> line;            // the last TAPS - 1 samples, then the current ones
};
