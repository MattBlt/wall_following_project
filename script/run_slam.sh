#!/usr/bin/env bash
#
# Fase 3: rigioca in slam_toolbox le bag registrate da run_wf.sh, con una
# configurazione data. Gazebo e il wall following NON girano: dalla bag arrivano
# /scan, la TF (odom -> base_link dell'EKF, statiche del robot) e /clock; slam_toolbox
# calcola map -> odom e /map, che si registrano in una bag d'uscita.
#
#   script/run_slam.sh base analisi/dati/wf_v040_01
#   script/run_slam.sh chiusura_off analisi/dati/wf_v040_0*
#   RATE=2 script/run_slam.sh base analisi/dati/wf_v040_01      # riproduzione a 2x
#   EKF=noicr script/run_slam.sh base analisi/dati/wf_v040_01   # EKF rifatto, senza odom_icr
#
# EKF=icr|noicr: l'EKF gira di nuovo durante il replay sui sensori registrati
# (/odom_noisy, /imu_noisy), con o senza odom_icr; la TF odom -> base_link della bag
# non si usa. Serve al confronto A/B dell'ingresso dell'EKF sugli STESSI dati.
# Vuoto (default): TF registrata, come prima. Uscita in slam/<variante>_ekf_<EKF>/.
#
# variante:  'base'  = solo config/slam_toolbox.yaml (quello installato)
#            <nome>  = slam_toolbox.yaml + analisi/varianti_slam/<nome>.yaml sopra
#
# Perché rigiocare invece di rifare la simulazione: tutte le configurazioni vedono
# ESATTAMENTE gli stessi dati (stesse scansioni, stessa deriva), quindi le differenze
# fra varianti vengono solo dai parametri. slam_toolbox gira in modo sync (elabora
# tutte le scansioni in coda): stessa bag + stessi parametri = stesso risultato,
# anche con RATE > 1. Va verificato una volta (passo 3.4 del piano).
#
# Uscita: $DATI/slam/<variante>/<prova>/   bag d'uscita + YAML usati
#         $DATI/slam/<variante>/<prova>.log   (DATI default analisi/dati/da_ordinare)

set +u    # gli script di setup di ROS usano variabili non definite. Niente 'set -m'.

WS="${WS:-$HOME/ros2_ws/wall_following_project}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
RATE="${RATE:-1}"
TIMEOUT_AVVIO=30        # s perché slam_toolbox risponda
TIMEOUT_PLAY=3600       # s oltre i quali la riproduzione è considerata piantata
ATTESA_FINE=8           # s dopo la fine della bag: > map_update_interval (5 s),
                        # così l'ultima /map entra nella bag d'uscita
GRAZIA=10
# uscita: $DATI/slam/<variante> (vedi analisi/dati/README.md)
DATI="${DATI:-analisi/dati/da_ordinare}"

# ingressi rigiocati; /odom e /odometry/filtered non servono a slam_toolbox ma
# finiscono nella bag d'uscita, così l'analisi legge un file solo
IN_TOPIC="/scan /tf /tf_static /clock /odom /odometry/filtered"
# uscite registrate (i topic che non esistono vengono semplicemente ignorati)
OUT_TOPIC="/tf /map /odom /odometry/filtered /pose /slam_toolbox/graph_visualization"

# Tutto ciò che può pubblicare /tf o /clock: se Gazebo o un EKF fossero vivi, la TF
# rigiocata si mescolerebbe con quella vera.
PROCESSI=(gzserver gzclient "gz camera" wall_follow_controller wall_detection lap_counter lib/limo_wf/homing lib/limo_wf/odom_icr
          odom_noise imu_noise ekf_node slam_toolbox_node rviz2 square_drive_test
          twist_watchdog robot_state_publisher joint_state_publisher
          "ros2 bag play" "ros2 bag record")

cd "$WS" || { echo "workspace non trovato: $WS"; exit 1; }
source "$ROS_SETUP"
source "$WS/install/setup.bash"

vivi() {
    local p pid
    for p in "${PROCESSI[@]}"; do
        for pid in $(pgrep -f -- "$p" 2>/dev/null); do
            [ "$pid" = "$$" ] && continue
            case "$(ps -o stat= -p "$pid" 2>/dev/null)" in
                Z*|"") continue ;;
            esac
            echo "$pid $(ps -o args= -p "$pid" 2>/dev/null)"
        done
    done | sort -u
}

pulisci() {
    local p t=0
    for p in "${PROCESSI[@]}"; do
        pkill -9 -f -- "$p" >/dev/null 2>&1
    done
    while [ -n "$(vivi)" ]; do
        sleep 1
        t=$((t + 1))
        [ "$t" -ge 10 ] && break
    done
    ros2 daemon stop >/dev/null 2>&1
    sleep 2
}

ferma() {
    local pid=$1 t=0
    [ -n "$pid" ] || return 0
    kill -INT "$pid" 2>/dev/null || return 0
    while kill -0 "$pid" 2>/dev/null; do
        sleep 1
        t=$((t + 1))
        if [ "$t" -ge "$GRAZIA" ]; then
            kill -9 "$pid" 2>/dev/null
            break
        fi
    done
    wait "$pid" 2>/dev/null
}

trap 'echo; echo "interrotto"; ferma "$bag_pid"; ferma "$ekf_pid"; ferma "$launch_pid"; pulisci; exit 130' INT TERM

if [ "$#" -lt 2 ]; then
    echo "uso: $0 <variante> <cartella prova> [<cartella prova> ...]"
    echo "     variante: base, oppure un nome in analisi/varianti_slam/ (senza .yaml)"
    exit 1
fi

variante=$1; shift
extra=""
if [ "$variante" != "base" ]; then
    extra="$WS/analisi/varianti_slam/$variante.yaml"
    [ -f "$extra" ] || { echo "variante non trovata: $extra"; exit 1; }
fi
base_yaml="$(ros2 pkg prefix limo_wf_bringup)/share/limo_wf_bringup/config/slam_toolbox.yaml"
[ -f "$base_yaml" ] || { echo "slam_toolbox.yaml non installato: colcon build?"; exit 1; }

# QoS di /tf_static in riproduzione: i listener della TF statica sottoscrivono in
# transient_local, e un publisher volatile non sarebbe compatibile (TF statica mai
# ricevuta, nessun errore esplicito).
QOS=$(mktemp --suffix=.yaml)
cat > "$QOS" <<'EOF'
/tf_static:
  history: keep_all
  reliability: reliable
  durability: transient_local
EOF

EKF="${EKF:-}"
case "$EKF" in
    "") ;;
    icr|noicr)
        IN_TOPIC="/scan /tf_static /clock /odom /odom_noisy /imu_noisy"
        if [ "$EKF" = icr ]; then ekf_icr=true; else ekf_icr=false; fi ;;
    *) echo "EKF deve essere icr, noicr o vuoto"; exit 1 ;;
esac

uscita="$DATI/slam/$variante${EKF:+_ekf_$EKF}"
mkdir -p "$uscita"

for prova in "$@"; do
    prova="${prova%/}"
    nome=$(basename "$prova")
    dest="$uscita/$nome"
    log="$uscita/$nome.log"

    if [ ! -f "$prova/metadata.yaml" ]; then
        echo "[$nome] nessuna bag in $prova, salto"
        continue
    fi
    if [ -e "$dest" ]; then
        echo "[$nome] esiste gia' in $uscita, salto"
        continue
    fi
    info=$(ros2 bag info "$prova" 2>/dev/null)
    mancano=""
    for tp in /scan /tf /tf_static /clock; do
        echo "$info" | grep -q "Topic: $tp " || mancano="$mancano $tp"
    done
    if [ -n "$mancano" ]; then
        echo "[$nome] la bag non contiene:$mancano (registrata prima della fase 3?), salto"
        continue
    fi

    echo "=== $nome · variante $variante · rate $RATE ==="
    pulisci
    orfani=$(vivi)
    if [ -n "$orfani" ]; then
        echo "    processi ancora vivi dopo la pulizia: annullato"
        echo "$orfani" | sed 's/^/        /'
        exit 1
    fi
    : > "$log"
    {
        echo "data:      $(date '+%F %T')"
        echo "commit:    $(git rev-parse --short HEAD)"
        echo "ingresso:  $prova"
        echo "variante:  $variante ${extra:+($extra)}"
        echo "rate:      $RATE"
        echo "ekf:       ${EKF:-TF registrata}"
    } >>"$log"
    if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
        echo "ATTENZIONE: albero sporco, modifiche non committate" | tee -a "$log"
    fi

    ros2 launch limo_wf_bringup slam.launch.py topic_map:=topics_sim.yaml \
        use_sim_time:=true sync:=true ${extra:+extra_params:="$extra"} >>"$log" 2>&1 </dev/null &
    launch_pid=$!
    ekf_pid=""
    if [ -n "$EKF" ]; then
        ros2 launch limo_wf_bringup ekf.launch.py topic_map:=topics_sim.yaml \
            use_sim_time:=true ekf_icr:=$ekf_icr >>"$log" 2>&1 </dev/null &
        ekf_pid=$!
    fi

    echo -n "    avvio"
    inizio=$SECONDS
    until timeout 5 ros2 param get /slam_toolbox mode >/dev/null 2>&1 </dev/null; do
        echo -n "."
        sleep 1
        if [ $((SECONDS - inizio)) -ge "$TIMEOUT_AVVIO" ]; then
            echo " slam_toolbox non risponde"
            tail -15 "$log"
            ferma "$launch_pid"; pulisci
            exit 1
        fi
    done
    echo " ok"

    # shellcheck disable=SC2086
    ros2 bag record -o "$dest" $OUT_TOPIC >>"$log" 2>&1 </dev/null &
    bag_pid=$!
    t=0
    while [ ! -d "$dest" ]; do
        sleep 1
        t=$((t + 1))
        if [ "$t" -ge 10 ]; then
            echo "    il recorder non e' partito:"
            tail -10 "$log"
            ferma "$bag_pid"; ferma "$launch_pid"; pulisci
            exit 1
        fi
    done
    sleep 2

    # configurazione usata davvero
    cp "$base_yaml" "$dest/"
    [ -n "$extra" ] && cp "$extra" "$dest/variante_$variante.yaml"

    echo "    riproduzione..."
    # shellcheck disable=SC2086
    if ! timeout "$TIMEOUT_PLAY" ros2 bag play "$prova" --rate "$RATE" \
            --qos-profile-overrides-path "$QOS" --topics $IN_TOPIC \
            >>"$log" 2>&1 </dev/null; then
        echo "    riproduzione fallita o scaduta:"
        tail -8 "$log"
    fi
    sleep "$ATTESA_FINE"

    ferma "$bag_pid"
    ferma "$ekf_pid"
    ferma "$launch_pid"
    pulisci
    echo "    fatto: $dest"
    echo
done
rm -f "$QOS"

echo "analisi:"
echo "  cd analisi && env -u PYTHONPATH uv run confronto_slam.py ${DATI#analisi/}/slam/$variante/*/"
