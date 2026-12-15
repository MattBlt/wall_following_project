# analisi/dati — indice

Dati delle prove (bag, CSV, figure, rapporti), ordinati per fase. Fuori da git. Ogni cartella
che contiene un grafico ha un `README.md` che lo spiega (cosa mostra, come si legge, numeri
della prova, comando per rigenerarlo).

Riordinata il 9/12/2026 con `analisi/riordina_dati.sh` (prima stava tutto sciolto qui).

```
dati/
├── fase0_deriva_odometria/          quadrato di 2 m, odometria con modello d'errore (21/10, seed 0)
│   └── quadrato_01..05/
├── fase1_wall_following/
│   ├── campagna_2026-11-12/         criterio di uscita a 0.2 / 0.4 / 0.6 m/s
│   │   └── wf_v020_01 ... wf_v060_03/
│   └── orbita_spigoli_convessi/     perché l'orbita si allarga e correzioni (banco, 9/12)
├── fase2_ekf/
│   ├── quadrati/                    5 quadrati con EKF, seed 1-5 (26/11) + riepilogo_ekf.csv
│   │   └── quadrato_01..05/
│   └── giro_wall_following/         un giro di wall following con EKF (26/11)
│       └── wf_v040_01/
├── fase3_slam/
│   ├── dataset/                     5 bag di wall following, 0.4 m/s, seed 1-5 (1/12)
│   │   └── wf_v040_01..05/          ← ingresso di run_slam.sh
│   ├── replay/                      le stesse bag rigiocate in slam_toolbox (1-2/12)
│   │   ├── base/                    configurazione di riferimento
│   │   ├── chiusura_off/            senza chiusura del loop
│   │   ├── fine_030, fine_060, fine_080/   sensibilità alla soglia delle chiusure
│   │   └── base_rate1/              controllo del determinismo (replay a 1×)
│   ├── prova_dal_vivo/slam_vivo_01/ SLAM acceso insieme a Gazebo (verifica d'integrazione)
│   ├── rapporto_esperimenti/        RAPPORTO.md e log degli esperimenti della fase 3
│   └── rapporto_verifica/           RAPPORTO.md e uscite della verifica d'integrazione
├── fase6_laboratorio/
│   └── 2026-12-03/                  giri con SLAM sul LIMO reale, RAPPORTO.md, mappe
└── da_ordinare/                     dove scrivono di default run_wf.sh, run_slam.sh, run_prove.sh
```

## Dove scrivono gli script

`run_wf.sh`, `run_slam.sh` e `run_prove.sh` scrivono in `$DATI`, di default
`analisi/dati/da_ordinare/`: niente più prove sciolte nella radice. Per una campagna nuova
conviene dare subito la cartella giusta:

```bash
DATI=analisi/dati/fase1_wall_following/campagna_2026-12-xx script/run_wf.sh 0.2 0.4 0.6
```

`criterio_uscita.py` scrive il riepilogo nella cartella madre della prima prova, quindi con le
prove raggruppate per campagna non sovrascrive più quello delle altre campagne.

## Corrispondenza con i percorsi vecchi

I `RAPPORTO.md` e lo storico citano ancora i percorsi di prima.

| prima (fino all'8/12) | adesso |
|---|---|
| `fase0_seed0/quadrato_0N` | `fase0_deriva_odometria/quadrato_0N` |
| `fase1_campagna/wf_*` | `fase1_wall_following/campagna_2026-11-12/wf_*` |
| `quadrato_0N`, `riepilogo_ekf.csv` | `fase2_ekf/quadrati/` |
| `fase2_wf/wf_v040_01` | `fase2_ekf/giro_wall_following/wf_v040_01` |
| `wf_v040_0N`, `criterio_uscita_riepilogo.*` | `fase3_slam/dataset/` |
| `slam/<variante>` | `fase3_slam/replay/<variante>` |
| `slam_vivo_01` | `fase3_slam/prova_dal_vivo/slam_vivo_01` |
| `fase3_esperimenti`, `fase3_verifica` | `fase3_slam/rapporto_esperimenti`, `fase3_slam/rapporto_verifica` |
| `reale` | `fase6_laboratorio/2026-12-03` |

Per rigiocare il dataset in SLAM dopo il riordino:

```bash
script/run_slam.sh base analisi/dati/fase3_slam/dataset/wf_v040_0*/
```
