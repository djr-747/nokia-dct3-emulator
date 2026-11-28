#include "gui_rf_fft.h"
#include <math.h>

int gui_rf_fft_power(double re[GUI_RF_FFT_N], double im[GUI_RF_FFT_N],
                     unsigned count, double db[GUI_RF_FFT_N])
{
    double window_sum = 0.0;
    unsigned i, j, len;
    if (!re || !im || !db || count < 2u || count > GUI_RF_FFT_N)
        return 0;
    for (i = 0; i < GUI_RF_FFT_N; ++i) {
        if (i < count) {
            double window = 0.5 - 0.5 * cos(2.0 * 3.14159265358979323846 *
                                           i / (count - 1u));
            re[i] *= window; im[i] *= window;
            window_sum += window;
        } else {
            re[i] = im[i] = 0.0;
        }
    }
    for (i = 1u, j = 0u; i < GUI_RF_FFT_N; ++i) {
        unsigned bit = GUI_RF_FFT_N >> 1u;
        for (; j & bit; bit >>= 1u)
            j ^= bit;
        j ^= bit;
        if (i < j) {
            double t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (len = 2u; len <= GUI_RF_FFT_N; len <<= 1u) {
        double angle = -2.0 * 3.14159265358979323846 / (double)len;
        double wr_step = cos(angle), wi_step = sin(angle);
        unsigned half = len >> 1u;
        for (unsigned base = 0u; base < GUI_RF_FFT_N; base += len) {
            double wr = 1.0, wi = 0.0;
            for (j = 0u; j < half; ++j) {
                unsigned a = base + j, b = a + half;
                double tr = wr * re[b] - wi * im[b];
                double ti = wr * im[b] + wi * re[b];
                re[b] = re[a] - tr; im[b] = im[a] - ti;
                re[a] += tr; im[a] += ti;
                {
                    double next_wr = wr * wr_step - wi * wi_step;
                    wi = wr * wi_step + wi * wr_step;
                    wr = next_wr;
                }
            }
        }
    }
    for (i = 0u; i < GUI_RF_FFT_N; ++i) {
        double power = re[i] * re[i] + im[i] * im[i];
        double normal = window_sum * 32768.0;
        double level = 10.0 * log10(power / (normal * normal) + 1.0e-12);
        if (level < -100.0) level = -100.0;
        if (level > 0.0) level = 0.0;
        db[i] = level;
    }
    return 1;
}

/* Pool in display order, including the wrap at the Nyquist boundary. */
double gui_rf_fft_column_peak(const double db[GUI_RF_FFT_N],
                              unsigned column, unsigned columns)
{
    double peak = -100.0;
    if (!db || !columns || columns > GUI_RF_FFT_N || column >= columns)
        return peak;
    unsigned first = column * GUI_RF_FFT_N / columns;
    unsigned end = (column + 1u) * GUI_RF_FFT_N / columns;
    for (unsigned bin = first; bin < end; ++bin) {
        double value = db[(bin + GUI_RF_FFT_N / 2u) % GUI_RF_FFT_N];
        if (value > peak) peak = value;
    }
    return peak;
}
