/* Common complex spectrum transform; padding is not captured RF data. */
#ifndef GUI_RF_FFT_H
#define GUI_RF_FFT_H
#define GUI_RF_FFT_N 512u
#define GUI_RF_FFT_MIN_SAMPLES 256u
/* Raw signed-16-bit component values in re/im[0..count). The workspace is
 * windowed and transformed in place; entries beyond count are zeroed.
 * Coherent Hann gain uses count, not the padded transform size. */
int gui_rf_fft_power(double re[GUI_RF_FFT_N], double im[GUI_RF_FFT_N],
                     unsigned count, double db[GUI_RF_FFT_N]);
/* Peak power for one fftshifted display column; no frequency bins omitted. */
double gui_rf_fft_column_peak(const double db[GUI_RF_FFT_N],
                              unsigned column, unsigned columns);
#endif
