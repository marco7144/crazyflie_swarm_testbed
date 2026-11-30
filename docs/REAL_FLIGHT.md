# Guida Operativa: Volo Reale con Crazyflie 2.1 Brushless e OptiTrack

Guida passo-passo per far volare il **Crazyflie 2.1 Brushless** in laboratorio (PRISMA Lab) usando **OptiTrack Motive 1.x (NatNet 2.7)**, **Crazyradio 2.0 / PA** e **Crazyswarm2** dentro Docker (`crazyflie_swarm_dev`).

I submodule modificati ([motion_capture_tracking](https://github.com/marco7144/motion_capture_tracking) e [libmotioncapture](https://github.com/marco7144/libmotioncapture)) gestiscono già automaticamente il protocollo NatNet `< 3.0` di Motive 1.x e la conversione destrogira degli assi da `Y-Up` (Motive) a `Z-Up` (ROS 2 / firmware Crazyflie).

### Versione testata (Crazyswarm2)
Questa guida e i file di configurazione sono stati testati con:
* **Repository:** `https://github.com/IMRCLab/crazyswarm2`
* **Branch:** `main`
* **Commit:** `f1e09954f56cd08e7d9aff5e13dc9a68795914a3`

*(Opzionale: se in futuro aggiornamenti su `main` dessero problemi, puoi allinearti alla versione testata dalla root della repo con `git -C ros2_ws/src/crazyswarm2 checkout f1e09954f56cd08e7d9aff5e13dc9a68795914a3`.)*

---

## 1. Prerequisiti sull'Host Linux (Rete, Multicast e USB)

### Rete Ethernet e rotta Multicast verso Motive
1. **Imposta un IPv4 statico** sulla scheda Ethernet collegata al PC Motive (`172.31.1.150`).
   * **Indirizzo:** `172.31.1.151` *(o un altro IP libero `172.31.1.x` diverso da `.150`)*
   * **Netmask:** `255.255.255.0` (`/24`)
   * **Gateway:** *vuoto* (o `0.0.0.0`) *(così Internet continua a passare dal Wi-Fi senza conflitti)*
2. Collega il cavo Ethernet e verifica la raggiungibilità di Motive:
   ```bash
   ping -c 2 172.31.1.150
   ```
3. Imposta sull'host la **rotta multicast** verso il gruppo usato da Motive (`239.255.42.99`).  
   **Perché:** se hai anche il Wi-Fi acceso (o la Ethernet non ha gateway), Linux senza questa rotta invia la richiesta IGMP sul Wi-Fi invece che sulla scheda Ethernet e il container non riceve nulla.
   * Prima individua il nome della scheda Ethernet sull'host cercando la riga con IP `172.31.1.x` *(su Linux i nomi tipici sono `enp...`, `eno...`, `eth0` oppure `enx...` per adattatori USB-Ethernet)*:
     ```bash
     ip -br a
     ```
   * Poi imposta la rotta usando `<INTERFACCIA>` e `<IP_LOCALE>` appena trovati:
     ```bash
     sudo ip route replace 239.255.42.99/32 dev <INTERFACCIA> src <IP_LOCALE>
     ```
     Esempio:
     ```bash
     sudo ip route replace 239.255.42.99/32 dev enp2s0 src 172.31.1.151
     ```
   *(Va rieseguito dopo ogni riavvio del PC o scollegamento del cavo.)*

### Permessi USB e riconoscimento Crazyradio in Docker
* Collega la **Crazyradio** **prima** di avviare il container; se la stacchi/riattacchi dopo (o compare `Errno 19: No such device`), riavvia il container.
  
* Verifica veloce dentro il container per controllare se vede la **Crazyradio**:
  ```bash
  lsusb | grep 1915
  ```

---

## 2. Trovare l'indirizzo radio (URI) con `cfclient`

### Installazione di `cfclient` sull'host *(salta questa parte se è già installato)*
Su Ubuntu recente è consigliato installarlo in un virtual environment Python secondo la [guida ufficiale Bitcraze](https://www.bitcraze.io/documentation/repository/crazyflie-clients-python/master/installation/install/):
```bash
sudo apt update && sudo apt install -y python3-venv libxcb-xinerama0 libxcb-cursor0
python3 -m venv ~/cfclient_venv
source ~/cfclient_venv/bin/activate
pip install --upgrade pip cfclient
```

### Lettura dell'URI e test preliminare con `cfclient`
Per leggere canale, data rate (`1M` o `2M`), indirizzo del drone e verificare che il drone risponda prima di usare ROS 2:
1. Sull'host avvia `cfclient` *(se hai seguito l'installazione sopra usa il comando qui sotto; se lo hai già installato altrove, avvialo dal tuo ambiente o direttamente con `cfclient`)*:
   ```bash
   source ~/cfclient_venv/bin/activate && cfclient
   ```
2. Accendi il Crazyflie, clicca **Scan**, leggi l'URI trovata (es. `radio://0/80/1M/E7E7E7E7E7`) e clicca **Connect**.
3. *(Test preliminare consigliato)* Con il drone fermo sul pavimento libero da ostacoli, controlla batteria e telemetria e fai un rapido **Arm / Disarm** da `cfclient` per confermare che radio e motori Brushless funzionino correttamente.
4. **Importante:** disconnetti e **chiudi `cfclient`** prima di avviare Crazyswarm2, perché la Crazyradio può essere usata da un solo processo alla volta.

---

## 3. File YAML di configurazione da copiare e controllare

Poiché `./setup_workspace.sh` clona **`IMRCLab/crazyswarm2` originale**, i file YAML di default non hanno le impostazioni del laboratorio. I due file già configurati e testati sono salvati nella cartella **`utils/`** nella root della repository: copiali in Crazyswarm2 dalla root del progetto con:
```bash
cp utils/crazyflies.yaml utils/motion_capture.yaml ros2_ws/src/crazyswarm2/crazyflie/config/
```

Dopo averli copiati, controlla le modifiche contenute nei due file dentro `ros2_ws/src/crazyswarm2/crazyflie/config/`:

### `crazyflies.yaml` (droni e tracking)
* `robots.cf231.uri`: da impostare sull'URI effettiva del drone trovata al punto 2 con `cfclient` *(es. `radio://0/80/1M/E7E7E7E7E7`; il nome del robot `cf231`, senza spazi, deve coincidere esattamente con il nome del Rigid Body su Motive)*.
* `robot_types.cf21.motion_capture.tracking`: modificato da `"librigidbodytracker"` a **`"vendor"`** (per usare il Rigid Body calcolato direttamente da Motive).

### `motion_capture.yaml` (connessione a Motive)
* `type: "optitrack"`
* `hostname: "172.31.1.150"` (IP del PC Windows con Motive, puoi controllarlo dalla sezione Data Streaming di Motive : Network Interface -> Local Interface)
* `interface_ip: "172.31.1.151"` *(adattare all'IP statico della scheda Ethernet del proprio PC)*
* Parametri NatNet `< 3.0` (Motive 1.x):
  ```yaml
  legacy_data_port: 1511 #sezione data streaming di motive, adavanced network options, "Data Port"
  legacy_multicast: true
  legacy_multicast_address: "239.255.42.99" #sezione data streaming di motive, advanced network options, "Multicast Interface"
  ```

### Verifica overlay ROS 2 (nel container)
Controlla che ROS 2 stia caricando il pacchetto compilato nel workspace (patchato) e non quello di sistema in `/opt/ros/jazzy`:
```bash
ros2 pkg prefix motion_capture_tracking
```
Deve stampare `/home/prisma/ros2_ws/install/motion_capture_tracking`.

---

## 4. Configurazione e sblocco di OptiTrack Motive (PC Windows)
1. **Crea il Rigid Body:** su Motive, dopo aver posizionato il drone nell'arena e verificato che venga visto dalle OptiTrack, seleziona i marker del drone, fai click destro → `Rigid Body → Create From Selected Markers`.
2. **Rinomina il Rigid Body:** vai sul menu in alto a sinistra `View → Rigid Body Properties` (oppure fai click destro sul Rigid Body appena creato → `Properties`); nella tab che si apre cambia il nome (di default `"Rigid Body 1"`) in **`cf231`** (uguale alla chiave in `crazyflies.yaml`).
3. **Pannello `Data Streaming`:**
   * `Broadcast Frame Data`: **attivo**
   * `Local Interface`: **`172.31.1.150`**
   * `Stream Markers`: **True**
   * `Stream Rigid Bodies`: **True**
   * `Remote Trigger`: **False**
   * `Type`: **`Multicast`**
   * `Command Port`: **`1510`** 
   * `Data Port`: **`1511`**  
   * `Multicast Interface`: **`239.255.42.99`**

---

## 5. Test preliminare della posa (a drone SPENTO)

Verifica prima la catena Motive → Docker → ROS 2 senza rischi ai motori:
* **Terminale 1 (container):**
  ```bash
  ros2 run motion_capture_tracking motion_capture_tracking_node --ros-args -r __node:=motion_capture_tracking --params-file ~/ros2_ws/src/crazyswarm2/crazyflie/config/motion_capture.yaml
  ```
  Output atteso: `[OptiTrack] NatNet 2.7.0.0 (RBdefs=1): Multicast 239.255.42.99:1511 on interface 172.31.1.151`.
* **Terminale 2 (container):**
  ```bash
  ros2 topic echo /poses
  ```
* **Controlla:** `name: cf231`; sollevando il drone in verticale deve aumentare **`position.z`** (conferma Z-Up); con `orientation.w ≈ 1`, spostando il drone in avanti lungo la freccia frontale deve aumentare **`position.x`**.
* Chiudi il nodo di test con `Ctrl+C`.

### Se il nodo resta su `logClouds=0` o `/poses` non stampa nulla (sblocco Motive)
Dopo un riavvio di Windows/Motive può capitare che Motive si leghi alla scheda delle telecamere o non apra il socket UDP:
1. Togli la spunta a **`Broadcast Frame Data`**.
2. Cambia `Local Interface` su **`Local Loopback`**, poi reimpostalo su **`172.31.1.150`**.
3. Rimetti la spunta su **`Broadcast Frame Data`**.

*(Check opzionale sul prompt Windows: `netstat -ano -p UDP | findstr 151` deve mostrare `172.31.1.150:1510` e `172.31.1.150:1511`. Verifica anche di aver lanciato la rotta multicast della Sezione 1 sull'host.)*

---

## 6. Avvio di Crazyswarm2 e verifica posa sul drone

1. Appoggia il drone **acceso** al centro dell'arena (`cfclient` chiuso).
2. **Terminale 1 (container):**
   ```bash
   ros2 launch crazyflie launch.py backend:=cflib teleop:=False rviz:=True
   ```
   *(Avvia `motion_capture_tracking_node`, `crazyflie_server` con driver `cflib` e `rviz2`; con `teleop:=False` non invia alcun comando di arm ai motori.)*
3. Attendi nei log la riga **`[cf231] is fully connected!`**.
4. **Terminale 2 (container)** — verifica che il filtro di Kalman a bordo stia ricevendo e fondendo le pose di OptiTrack:
   ```bash
   ros2 topic echo /cf231/pose --once
   ```
   Controlla che `(x, y, z)` coincida con `/poses`, che roll/pitch (`orientation.x`, `orientation.y`) da fermo siano `≈ 0` e che il modello in RViz2 segua il drone mentre lo sposti a mano.

---

## 7. Test `arm` / `disarm` a terra (senza decollo)

Il Crazyflie 2.1 Brushless ha il blocco motori hardware: richiede **`arm(True)`** per far girare i motori al minimo e **`arm(False)`** per fermarli.  
*(Questo test a terra funziona anche se il drone **non** è tracciato da OptiTrack.)*

### Da terminale
```bash
ros2 service call /cf231/arm crazyflie_interfaces/srv/Arm "{arm: true}" && sleep 3 && ros2 service call /cf231/arm crazyflie_interfaces/srv/Arm "{arm: false}"
```

### Da script ufficiale
```bash
ros2 run crazyflie_examples arming
```
*(Arma i droni, attende ~3s e li disarma automaticamente.)*

### Da GUI `rqt` (Service Caller)
1. Apri `rqt` in un secondo terminale del container → `Plugins → Services → Service Caller`.
2. Seleziona **`/cf231/arm`** → imposta `arm: true` → **Call** (i motori girano al minimo a terra).
3. Imposta `arm: false` → **Call** (i motori si fermano).

---

## 8. Volo reale tramite `rqt`

> **Prerequisito:** prima di decollare, verifica che il drone sia dentro l'arena tracciato da OptiTrack e che `/cf231/pose` riceva la posa corretta (Sezione 6).

> **Emergenza (da tenere pronta in un terminale):**
> ```bash
> ros2 service call /all/emergency std_srvs/srv/Empty
> ```

### Volo da GUI `rqt` (Service Caller)
In `rqt` (`Plugins → Services → Service Caller`), con il drone al centro dell'arena, esegui in ordine:
1. **`/cf231/arm`** → `arm: true` → **Call**
2. **`/cf231/takeoff`** → `group_mask: 0`, `height: 0.3`, `duration: {sec: 10, nanosec: 0}` → **Call**
3. **`/cf231/land`** → `group_mask: 0`, `height: 0.0`, `duration: {sec: 10, nanosec: 0}` → **Call**
4. **`/cf231/arm`** → `arm: false` → **Call**
5. In caso di emergenza: **`/all/emergency`** → **Call**.

---

## 9. Troubleshooting rapido

| Problema | Causa e soluzione |
| :--- | :--- |
| `Errno 19: No such device` | Crazyradio inserita dopo l'avvio del container o disconnessa: esegui `docker restart crazyflie_swarm_dev` sull'host. |
| `Access denied` sulla Crazyradio USB | GID `plugdev` non allineato col container: imposta `MODE="0666"` in `/etc/udev/rules.d/99-bitcraze.rules` e ricarica `udev`. |
| `ros2 topic echo /poses` non stampa nulla (o `logClouds=0`) | Riesegui `sudo ip route replace 239.255.42.99/32 dev <INTERFACCIA> src <IP_LOCALE>` sull'host; poi su Motive togli la spunta a `Broadcast Frame Data`, imposta `Local Interface` su `Local Loopback`, reimpostalo su `172.31.1.150` e rimetti la spunta a `Broadcast Frame Data`. |
| `/cf231/pose` non pubblica o resta fermo | `cfclient` aperto, URI errata in `crazyflies.yaml`, oppure nome Rigid Body su Motive diverso da `cf231`. |
