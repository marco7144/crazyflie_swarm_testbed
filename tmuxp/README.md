# Sessioni Multi-Terminale con `tmux` e `tmuxp`

Configurazioni dichiarative `tmuxp` per avviare in un'unica schermata tutti i processi di ogni scenario (simulatore, server Crazyswarm2, script di volo e monitoraggio).

---

## Scenari disponibili

### CrazySim + MuJoCo (4 droni)
* **Modello standard (`cf2x_L250`):**
  ```bash
  tmuxp load ~/tmuxp/crazysim_mujoco.yml
  ```
* **Modello Crazyflie 2.1 Brushless (`cf21B_500`):**
  ```bash
  CF_MODEL=cf21B_500 tmuxp load ~/tmuxp/crazysim_mujoco.yml
  ```

### CrazySim + Gazebo Harmonic (4 droni)
* **Modello standard:**
    ```bash
    tmuxp load ~/tmuxp/crazysim_gazebo.yml
    ```

### Webots + CrazySim SITL (4 droni)
* **Modello standard (`cf2x_T350`):**
  ```bash
  tmuxp load ~/tmuxp/webots_crazysim.yml
  ```
* **Modello Crazyflie 2.1 Brushless (`cf21B_500`):**
  ```bash
  CF_MODEL=cf21B_500 tmuxp load ~/tmuxp/webots_crazysim.yml
  ```

### Crazyflow (MuJoCo / JAX)
```bash
tmuxp load ~/tmuxp/crazyflow_mujoco.yml
```

### Volo Reale (OptiTrack + Crazyradio)
```bash
tmuxp load ~/tmuxp/real_flight.yml
```

> Il server Crazyswarm2 (`crazyflie_server`), gli script di volo e `rqt` sono già pre-scritti sul prompt dei relativi riquadri (`enter: false`):
> 1. Quando vedi il simulatore 3D avviato, clicca sul riquadro del **server** e premi `INVIO`.
> 2. Quando tutti i droni mostrano `is fully connected!`, clicca sul riquadro dello **script di volo** (o `rqt`) e premi `INVIO`.

---

## Comandi rapidi `tmux` (configurazione `docker/tmux.conf`)

La configurazione del container imposta il prefisso su **`Ctrl+a`** (al posto del default `Ctrl+b`) e abilita il **mouse** (`set -g mouse on`):

| Azione | Scorciatoia |
| :--- | :--- |
| Cambiare riquadro (*pane*) | Click con il mouse **oppure** `Alt + Frecce` (senza prefisso) |
| Cambiare scheda (*window*) | Click sul nome della scheda in basso **oppure** `Ctrl+a` poi `n` (prossima) / `p` (precedente) |
| Dividere il riquadro in verticale / orizzontale | `Ctrl+a` poi `\|` (verticale) / `-` (orizzontale) |
| Attivare/disattivare input simultaneo su tutti i riquadri | `Ctrl+a` poi `Ctrl+Shift+Y` (`synchronize-panes`) |
| Scorrere i log | Rotellina del mouse (o `Ctrl+a` poi `[`, esci con `q`) |
| Uscire lasciando la sessione attiva (*detach*) | `Ctrl+a` poi `d` (rientri con `tmux attach`) |
| Chiudere completamente la sessione | `tmux kill-session` da un riquadro **oppure** `Ctrl+a` poi `:kill-session` + `INVIO` |
