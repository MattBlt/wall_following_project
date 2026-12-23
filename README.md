# Wall following su AgileX LIMO

Wall following (inseguimento di una parete con il LiDAR) per il robot AgileX LIMO in configurazione
differenziale, con ROS 2 Humble. Comprende controllo, EKF, SLAM, conteggio dei giri e homing alla posa
di partenza, in simulazione (Gazebo) e sul robot reale.

## Pacchetti (`src/`)

| Pacchetto | Contenuto |
|---|---|
| `limo_wf` | Nodi Python (ament_python): rilevamento parete, controllore, homing, conteggio giri, odometria con ICR, tastiera. |
| `limo_wf_bringup` | Launch (`sim`, `real`, `driver_real`, `rviz`, `ekf`, `slam`, `wall_following`), parametri yaml (EKF, slam_toolbox, topic sim/reale, nodi) e configurazioni RViz. |
| `limo_wf_msgs` | Messaggio custom `WallInfo` (stato della parete seguita nel frame del robot). |
| `limo_wf_sim` | Modello (urdf, mesh), mondo Gazebo, launch `gazebo.launch.py` e script di supporto (rumore su odometria e IMU, watchdog su `cmd_vel`, export bag). |

## Compilazione

```bash
source /opt/ros/humble/setup.bash
cd <workspace>
colcon build
source install/setup.bash
```

## Come si lancia

### Simulazione

```bash
ros2 launch limo_wf_bringup sim.launch.py
```

Avvia Gazebo, wall following, EKF, SLAM e RViz. Argomenti principali:

| Argomento | Default | Effetto |
|---|---|---|
| `laps` | `0` | Numero di giri; con `laps:=3` parte da solo e si ferma dopo 3 giri. |
| `homing` | `true` | Homing alla posa di partenza a fine giri. |
| `slam` | `true` | Avvia lo SLAM (senza, niente conteggio dei giri). |
| `ekf` | `true` | Avvia l'EKF (lo SLAM ne ha bisogno). |
| `rviz` | `true` | Avvia RViz. |
| `rviz_config` | scelta automatica | `slam.rviz` con lo SLAM, altrimenti `wall_following.rviz`. |

Esempio: `ros2 launch limo_wf_bringup sim.launch.py laps:=3 homing:=false`.

### Robot reale

1. Collegarsi al robot via SSH (due terminali).
2. Sul robot, caricare a mano l'ambiente (ROS 2 Humble e `install/setup.bash` del workspace).
3. Sul robot, primo terminale: driver (replica del bringup del costruttore, con le correzioni del laser).
   ```bash
   ros2 launch limo_wf_bringup driver_real.launch.py            # con EKF
   ros2 launch limo_wf_bringup driver_real.launch.py pub_odom_tf:=True   # senza EKF
   ```
4. Sul robot, secondo terminale: wall following.
   ```bash
   ros2 launch limo_wf_bringup real.launch.py laps:=3
   ```
   Argomenti: `laps`, `homing`, `ekf`, `slam`, `use_sim_time` (default `false`),
   `laser_yaw_offset_deg` (default `0`: la calibrazione del LiDAR sta in `laser_yaw_deg` di `driver_real`).
5. Sul PC (stessa rete ROS), RViz:
   ```bash
   ros2 launch limo_wf_bringup rviz.launch.py
   ```
   Argomenti: `config` (default `wall_following.rviz`), `use_sim_time`.

Il nodo `tastiera` va lanciato in un terminale vero (non da launch), meglio sul PC:
`ros2 run limo_wf tastiera` (H homing, S/spazio stop, Q esci).

## Nodi

Pacchetto `limo_wf`:

- `wall_detection`: dalla scansione LiDAR stima la parete seguita e pubblica `wall_info` (e i marker per RViz).
- `wall_follow_controller`: da `wall_info` e giroscopio calcola `cmd_vel` (anello sull'angolo), con watchdog e abilitazione.
- `lap_counter`: fa partire il giro, conta i giri (posa corretta dallo SLAM) e ferma il robot dopo `laps` giri.
- `homing`: riporta il robot alla posa di partenza (percorso sulla mappa dello SLAM, poi legge di Aicardi et al. 1994).
- `odom_icr`: aggiunge all'odometria delle ruote la velocita' laterale dovuta allo slittamento (skid-steer).
- `tastiera`: comandi da tastiera (homing, stop).

Pacchetto `limo_wf_sim` (script): `twist_watchdog`, `odom_noise`, `imu_noise`, `export_bag`, `square_drive_test`.

Nodi esterni usati dai launch: `robot_localization` (EKF), `slam_toolbox`, `rviz2`.

## Analisi

Gli script di analisi dei dati delle prove sono in `analisi/` e si eseguono con `uv`
(ambiente in `analisi/.venv`, `uv sync`). Vedi [analisi/README.md](analisi/README.md).

## Tesi

Il testo della tesi (LaTeX) e' in `tesi/` (`tesi.tex`, `tesi.bib`).

## Script di prova

Gli script batch (`run_wf.sh`, `run_slam.sh`, `run_prove.sh`, `run_homing.sh`) sono in `script/` e si lanciano dalla radice del workspace, ad esempio `script/run_wf.sh 0.2 0.4 0.6`.
