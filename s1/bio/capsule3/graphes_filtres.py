"""
GEL-4072/7072 - Devoir (2%)
Generation des graphes avant/apres filtrage pour ECG, EMG et PPG.

Pour chaque signal, on affiche 5 sous-graphes empiles:
  1. Signal brut
  2. Apres notch DC
  3. Apres notch 60 Hz (ou 10 Hz pour le PPG, cf. remarque dans filtres_signaux.py)
  4. Apres passe-bas IIR
  5. Apres passe-bas FIR (bonus)

Un zoom sur les premieres secondes est ajoute pour mieux voir la forme d'onde
(surtout utile pour l'ECG et le PPG ou le signal complet est trop dense
pour bien voir les battements).
"""

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# Frequences d'echantillonnage de chaque signal (cf. enonce du devoir)
FS = {"ecg": 2000.0, "emg": 2000.0, "ppg": 32.0}

# Duree (en secondes) affichee dans le graphe "zoom"
ZOOM_S = {"ecg": 3.0, "emg": 1.0, "ppg": 15.0}

ETAPES = [
    ("brut", "Signal brut"),
    ("notch_dc", "Apres notch DC"),
    ("notch_60hz", "Apres notch 60 Hz"),
    ("passe_bas_iir", "Apres passe-bas IIR"),
    ("passe_bas_fir_bonus", "Apres passe-bas FIR (bonus)"),
]


def tracer_signal(nom_signal):
    df = pd.read_csv(f"{nom_signal}_filtre.csv")
    fs = FS[nom_signal]
    t = np.arange(len(df)) / fs

    # --- Graphe complet (toutes les etapes, tout le signal) ---
    fig, axes = plt.subplots(len(ETAPES), 1, figsize=(11, 10), sharex=True)
    for ax, (col, titre) in zip(axes, ETAPES):
        ax.plot(t, df[col], linewidth=0.6, color="#b3242c")
        ax.set_ylabel(titre, fontsize=9)
        ax.grid(alpha=0.3)
    axes[-1].set_xlabel("Temps (s)")
    fig.suptitle(f"{nom_signal.upper()} - Etapes de filtrage (signal complet)", fontsize=13, weight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.97])
    fig.savefig(f"{nom_signal}_filtrage_complet.png", dpi=150)
    plt.close(fig)

    # --- Graphe zoome (les X premieres secondes) ---
    n_zoom = int(ZOOM_S[nom_signal] * fs)
    n_zoom = min(n_zoom, len(df))
    fig, axes = plt.subplots(len(ETAPES), 1, figsize=(11, 10), sharex=True)
    for ax, (col, titre) in zip(axes, ETAPES):
        ax.plot(t[:n_zoom], df[col].values[:n_zoom], linewidth=1.0, color="#b3242c")
        ax.set_ylabel(titre, fontsize=9)
        ax.grid(alpha=0.3)
    axes[-1].set_xlabel("Temps (s)")
    fig.suptitle(f"{nom_signal.upper()} - Etapes de filtrage (zoom {ZOOM_S[nom_signal]} s)", fontsize=13, weight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.97])
    fig.savefig(f"{nom_signal}_filtrage_zoom.png", dpi=150)
    plt.close(fig)

    # --- Graphe superpose: brut vs. resultat final (IIR) ---
    fig, ax = plt.subplots(figsize=(11, 4))
    ax.plot(t[:n_zoom], df["brut"].values[:n_zoom], label="Brut", linewidth=0.8, alpha=0.6, color="gray")
    ax.plot(t[:n_zoom], df["passe_bas_iir"].values[:n_zoom], label="Filtre (IIR final)", linewidth=1.0, color="#b3242c")
    ax.set_xlabel("Temps (s)")
    ax.set_ylabel("Amplitude")
    ax.set_title(f"{nom_signal.upper()} - Brut vs. filtre (zoom {ZOOM_S[nom_signal]} s)")
    ax.legend()
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(f"{nom_signal}_brut_vs_filtre.png", dpi=150)
    plt.close(fig)

    print(f"Graphes generes pour {nom_signal}")


if __name__ == "__main__":
    for signal in ["ecg", "emg", "ppg"]:
        tracer_signal(signal)
