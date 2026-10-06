import numpy as np
import pandas as pd

# 1. Filtre Notch DC 
def filtre_notch_dc(signal, fc, fs):
    R = 0.99  
    y = np.zeros(len(signal))
    x_prev = signal[0]
    y_prev = 0.0
    for n in range(len(signal)):
        y[n] = (signal[n] - x_prev) + R * y_prev
        x_prev = signal[n]
        y_prev = y[n]
    return y

# 2. Filtre Notch à une fréquence spécifique f0 = 60 Hz
def filtre_notch_freq(signal, f0, fs, r=0.90):
    w0 = 2.0 * np.pi * f0 / fs
    cos_w0 = np.cos(w0)
    b0, b1, b2 = 1.0, -2.0 * cos_w0, 1.0
    a1, a2 = -2.0 * r * cos_w0, r**2

    y = np.zeros(len(signal))
    x1, x2 = signal[0], signal[0]
    y1, y2 = 0.0, 0.0
    for n in range(len(signal)):
        y[n] = b0 * signal[n] + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
        x2, x1 = x1, signal[n]
        y2, y1 = y1, y[n]
    return y

# 3. Filtre Passe-Bas IIR Butterworth 2e ordre ( choisi pour avoir aucune ondulation et reponse propre)
def filtre_passe_bas_iir(signal, fc, fs):
    K = np.tan(np.pi * fc / fs)
    norm = 1.0 / (1.0 + np.sqrt(2.0) * K + K**2)
    b0 = (K**2) * norm
    b1 = 2.0 * b0
    b2 = b0
    a1 = 2.0 * (K**2 - 1.0) * norm
    a2 = (1.0 - np.sqrt(2.0) * K + K**2) * norm

    y = np.zeros(len(signal))
    x1, x2 = signal[0], signal[0]
    y1, y2 = 0.0, 0.0
    for n in range(len(signal)):
        y[n] = b0 * signal[n] + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
        x2, x1 = x1, signal[n]
        y2, y1 = y1, y[n]
    return y

# 4. Bonus : Filtre Passe-Bas FIR 
def filtre_passe_bas_fir(signal, fc, fs, ordre=50):
    N = ordre + 1
    n = np.arange(N)
    h = np.sinc(2.0 * (fc / fs) * (n - ordre / 2.0))
    w = 0.54 - 0.46 * np.cos(2.0 * np.pi * n / ordre)
    b = h * w
    b /= np.sum(b)

    y = np.zeros(len(signal))
    buffer = np.full(N, signal[0], dtype=float)
    for i in range(len(signal)):
        buffer[1:] = buffer[:-1]
        buffer[0] = signal[i]
        y[i] = np.dot(b, buffer)
    return y


if __name__ == "__main__":
    # Lecture des 3 signaux bruts
    ecg = pd.read_csv('ecg_data.csv', header=None)[0].values.astype(float)
    emg = pd.read_csv('emg_data.csv', header=None)[0].values.astype(float)
    ppg = pd.read_csv('ppg_data.csv', header=None)[0].values.astype(float)

    # 1. Filtrage ECG (Fs = 2000 Hz)
    ecg_dc    = filtre_notch_dc(ecg, fc=0.5, fs=2000.0)
    ecg_notch = filtre_notch_freq(ecg_dc, f0=60.0, fs=2000.0)
    ecg_iir   = filtre_passe_bas_iir(ecg_notch, fc=45.0, fs=2000.0)
    ecg_fir   = filtre_passe_bas_fir(ecg_notch, fc=45.0, fs=2000.0, ordre=100)

    # 2. Filtrage EMG (Fs = 2000 Hz)
    emg_dc    = filtre_notch_dc(emg, fc=10.0, fs=2000.0)
    emg_notch = filtre_notch_freq(emg_dc, f0=60.0, fs=2000.0)
    emg_iir   = filtre_passe_bas_iir(emg_notch, fc=400.0, fs=2000.0)
    emg_fir   = filtre_passe_bas_fir(emg_notch, fc=400.0, fs=2000.0, ordre=60)

    # 3. Filtrage PPG (Fs = 32 Hz)
    ppg_dc    = filtre_notch_dc(ppg, fc=0.5, fs=32.0)
    ppg_notch = filtre_notch_freq(ppg_dc, f0=60.0, fs=32.0, r=0.96)
    ppg_iir   = filtre_passe_bas_iir(ppg_notch, fc=6.0, fs=32.0)
    ppg_fir   = filtre_passe_bas_fir(ppg_notch, fc=6.0, fs=32.0, ordre=14)

    # Sauvegarde des fichiers .csv
    np.savetxt('ecg_filtered_iir.csv', ecg_iir, fmt='%.6f')
    np.savetxt('ecg_bonus_fir.csv', ecg_fir, fmt='%.6f')

    np.savetxt('emg_filtered_iir.csv', emg_iir, fmt='%.6f')
    np.savetxt('emg_bonus_fir.csv', emg_fir, fmt='%.6f')

    np.savetxt('ppg_filtered_iir.csv', ppg_iir, fmt='%.6f')
    np.savetxt('ppg_bonus_fir.csv', ppg_fir, fmt='%.6f')