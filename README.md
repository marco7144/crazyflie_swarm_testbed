# Crazyflie Swarm Testbed (ROS 2 Jazzy & Mixed-Reality)

Testbed sperimentale e di simulazione per uno sciame di Crazyflie

## Prerequisiti di Sistema (Host)
1. **Docker Engine** e **Docker Compose** installati.
2. *(Opzionale, consigliato per GPU NVIDIA)*: Driver ufficiali NVIDIA e [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).

## Avvio Rapido

### 0. Clonazione e download dipendenze esterne
Se cloni il repository su un nuovo computer (usa `--recursive` per scaricare anche i submodule [motion_capture_tracking](https://github.com/marco7144/motion_capture_tracking) e [libmotioncapture](https://github.com/marco7144/libmotioncapture)):
```bash
git clone --recursive https://github.com/marco7144/crazyflie_swarm_testbed.git
cd crazyflie_swarm_testbed
./setup_workspace.sh
```

> **Versione testata (`IMRCLab/crazyswarm2`):** branch `main`, commit `f1e09954f56cd08e7d9aff5e13dc9a68795914a3` *(opzionale: in caso di incompatibilità future su `main`, allineati con `git -C ros2_ws/src/crazyswarm2 checkout f1e09954f56cd08e7d9aff5e13dc9a68795914a3`)*.

### 1. Build dell'immagine Docker

> **Nota:** i comandi qui sotto costruiscono l'**immagine completa (monolitica)** con tutti i simulatori inclusi (comandi più semplici, ma occupa più spazio su disco). Se preferisci un'immagine più leggera e specifica (es. solo `base` per i droni reali), segui invece [Docker Multi-Stage & Profili](docker/multistage/README.md).

* **PC con GPU NVIDIA:**
```bash
docker compose build
```
* **PC con GPU Intel / AMD Radeon:**
```bash
docker compose -f docker-compose.intel-amd.yml build
```

### 2. Avvio del container
* **PC con GPU NVIDIA:**
```bash
docker compose up -d
```
* **PC con GPU Intel / AMD Radeon:**
```bash
docker compose -f docker-compose.intel-amd.yml up -d
```

### 3. Accesso alla shell del container
```bash
docker compose exec swarm-dev bash
```
oppure:
```bash
docker exec -it crazyflie_swarm_dev bash
```

### 4. Compilazione all'interno del container
All'interno del container (da eseguire la prima volta o dopo modifiche al codice):

* **Compilazione firmware SITL CrazySim (cf2):**
  ```bash
  mkdir -p /home/prisma/CrazySim/crazyflie-firmware/sitl_make/build
  cd /home/prisma/CrazySim/crazyflie-firmware/sitl_make/build
  cmake .. && make -j$(nproc) all
  ```

* **Compilazione Workspace ROS 2:**
  ```bash
  cd /home/prisma/ros2_ws
  sudo apt update
  rosdep install --from-paths src --ignore-src -y
  colcon build --symlink-install
  source install/setup.bash
  ```

---

## Guide Operative

| Guida | Contenuto |
| :--- | :--- |
| **[Simulazioni](docs/SIMULATION.md)** | Test e avvio simulatori (RViz2, Crazyswarm2 SITL, CrazySim MuJoCo/Gazebo, Webots, Crazyflow) |
| **[Volo Reale in Laboratorio](docs/REAL_FLIGHT.md)** | Configurazione di rete, `cfclient`, file YAML, OptiTrack Motive 1.x, test `arm`/`disarm` e volo tramite `rqt` |
| **[Sessioni Tmux & Tmuxp](tmuxp/README.md)** | Avvio multi-terminale con `tmuxp` per i simulatori (CrazySim MuJoCo/Gazebo/Webots, Crazyflow) e per il volo reale |
| **[Docker Multi-Stage & Profili](docker/multistage/README.md)** | Build modulare e avvio dei profili separati (es. `base` solo per droni reali, `webots`, `mujoco`, `full`) |
