# analisi — script di analisi delle prove

Tutto si esegue dalla cartella `analisi/` con `uv` (dipendenze in `pyproject.toml`, nessun ROS).
I dati sono in `dati/` (indice in `dati/README.md`). Le bag si leggono con `rosbags`.
Gli script che scrivono nella cartella delle prove sovrascrivono le figure/CSV già presenti.

| script | cosa fa | ingresso | uscita | comando |
|---|---|---|---|---|
| `plot_deriva.py` | fase 0: deriva dell'odometria grezza contro ground truth. I CSV li crea `src/limo_wf_sim/scripts/export_bag.py` (ambiente ROS) | `dati/fase0_deriva_odometria/quadrato_0N` | PNG nella cartella della prova | `uv run plot_deriva.py dati/fase0_deriva_odometria/quadrato_01` |
| `criterio_uscita.py` | fase 1: errore dalla parete vera sui dritti, deviazione agli spigoli, giri | `dati/fase1_wall_following/campagna_*/wf_*` | `criterio_uscita.png` per prova, riepilogo nella cartella madre | `env -u PYTHONPATH uv run criterio_uscita.py dati/fase1_wall_following/campagna_2026-11-12/wf_*` |
| `confronto_campagne.py` | confronto fra due campagne di wall following (usa `banco/banco_cinematico.py`, `stanza_gazebo.json`) | due cartelle `campagna_*` | `confronto_campagne.png` nella seconda | `env -u PYTHONPATH uv run confronto_campagne.py dati/fase1_wall_following/campagna_2026-11-12 dati/fase1_wall_following/campagna_2026-12-09` |
| `confronto_ekf.py` | fase 2: odometria grezza contro EKF, con previsioni teoriche | `dati/fase2_ekf/quadrati/quadrato_0N` (o `giro_wall_following`) | `confronto_ekf.png/.csv` per prova, `riepilogo_ekf.csv` | `env -u PYTHONPATH uv run confronto_ekf.py dati/fase2_ekf/quadrati/quadrato_*` |
| `confronto_slam.py` | fase 3: posa SLAM contro EKF e ground truth, correzioni, chiusure del loop, mappa | `dati/fase3_slam/replay/<variante>/wf_v040_0N` | `confronto_slam.png`, `confronto_slam.csv`, `chiusure_slam.csv` per prova, `riepilogo_slam.csv` | `env -u PYTHONPATH uv run confronto_slam.py dati/fase3_slam/replay/base/*/` |
| `homing.py` | fase 5: errore vero dell'homing (Aicardi) | `dati/fase5_homing/<data>/homing_*/` | `riepilogo_homing.csv`, `homing.png` nella cartella madre | `env -u PYTHONPATH uv run homing.py dati/fase5_homing/<data>/homing_*/` |
| `analisi_lab_reale.py` | fase 6: giri con SLAM sul robot reale, senza ground truth (giroscopio, ICP, qualità SLAM) | `dati/fase6_laboratorio/2026-12-03/giro_slam_0N` | `analisi_lab.png`, `riepilogo_lab.csv` nella cartella madre | `env -u PYTHONPATH uv run analisi_lab_reale.py dati/fase6_laboratorio/2026-12-03/giro_slam_01 dati/fase6_laboratorio/2026-12-03/giro_slam_02` |

`riordina_dati.sh` ha fatto il riordino di `dati/` del 9/12 (idempotente, vedi l'intestazione).
`stanza_gazebo.json` è la pianta della stanza usata da più script.

## banco/ (senza ROS né Gazebo; spiegazione in `banco/README.md`)

| script | cosa fa | ingresso | uscita | comando |
|---|---|---|---|---|
| `banco_cinematico.py` | libreria: stanza, LiDAR simulato, codice vero dei nodi, modello d'attuatore | (importato) | - | - |
| `identifica_attuatore.py` | ricava i parametri d'attuatore dalle bag | `dati/fase3_slam/dataset/wf_v040_01` (Gazebo), `dati/fase6_laboratorio/2026-12-03/giro_slam_01` (reale, lento) | stampa i parametri | `env -u PYTHONPATH uv run banco/identifica_attuatore.py --gazebo dati/fase3_slam/dataset/wf_v040_01` |
| `orbita_convessa.py` | perché l'orbita sui convessi si allarga e le correzioni | opz. `distanza_vera.csv` di una prova | `decomposizione.png`, `correzioni.png`, `confronto_giro.csv` in `dati/fase1_wall_following/orbita_spigoli_convessi/` | `env -u PYTHONPATH uv run banco/orbita_convessa.py` |
| `stima_resa.py` | stima in linea della resa in rotazione | - | `stima_resa.png` (stessa cartella) | `env -u PYTHONPATH uv run banco/stima_resa.py` |
| `homing_banco.py` | banco dell'homing | - | `banco/homing_banco.csv`, `banco/homing_banco.png` | `env -u PYTHONPATH uv run banco/homing_banco.py` |
