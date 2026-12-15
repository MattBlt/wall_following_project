#!/usr/bin/env bash
#
# Esegue una serie di prove del quadrato con seed diversi, per la
# ripetibilita' della deriva odometrica (criterio di uscita fase 0).
#
#   script/run_prove.sh 1 2 3 4 5
#
# Per ogni seed: sim pulita (headless), attesa del primo messaggio vero
# su /odom_noisy, controllo che nessun processo sia sopravvissuto alla pulizia,
# registrazione, percorso, chiusura, esportazione in CSV.
#
# Le prove finiscono in analisi/dati/quadrato_<seed>/, il log in
# analisi/dati/quadrato_<seed>.log

set +u    # gli script di setup di ROS usano variabili non definite.
          # NIENTE 'set -m': con il job control un processo in background
          # che tocca il terminale viene sospeso (SIGTTIN), e il recorder
          # resterebbe vivo senza registrare nulla.

WS="${WS:-$HOME/ros2_ws/wall_following_project}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
TIMEOUT_AVVIO=90        # s per vedere il primo messaggio su /odom_noisy
TIMEOUT_PERCORSO=300    # s oltre i quali il percorso e' considerato piantato
GRAZIA=10               # s concessi a un processo per chiudersi da solo
# Tutti i processi che una prova avvia, per pulisci() e per la guardia contro
# gli orfani: un pattern per elemento, cercato nella riga di comando (pgrep -f).
# Array e non stringa: "gz camera" contiene uno spazio.
PROCESSI=(gzserver gzclient "gz camera" wall_follow_controller wall_detection lap_counter lib/limo_wf/homing lib/limo_wf/odom_icr
          odom_noise imu_noise ekf_node slam_toolbox_node rviz2 square_drive_test
          twist_watchdog robot_state_publisher joint_state_publisher)

cd "$WS" || { echo "workspace non trovato: $WS"; exit 1; }

source "$ROS_SETUP"
source "$WS/install/setup.bash"

# PID e riga di comando dei processi di PROCESSI ancora vivi, uno per riga.
# Gli zombie (stato Z) sono esclusi: sono gia' morti e aspettano solo il padre.
vivi() {
    local p pid
    for p in "${PROCESSI[@]}"; do
        for pid in $(pgrep -f -- "$p" 2>/dev/null); do
            case "$(ps -o stat= -p "$pid" 2>/dev/null)" in
                Z*|"") continue ;;
            esac
            echo "$pid $(ps -o args= -p "$pid" 2>/dev/null)"
        done
    done | sort -u
}

# Ammazza tutto quello che una prova puo' lasciare in giro, e aspetta che
# sia sparito davvero.  Ferma anche il daemon di ros2: tiene in memoria il
# grafo della prova precedente, compresi i nodi gia' morti, e farebbe
# credere che la nuova simulazione sia pronta quando non lo e'.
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

# SIGINT, attesa limitata, poi SIGKILL: senza limite 'ros2 launch' puo'
# non uscire mai e lo script resterebbe appeso.
ferma() {
    local pid=$1 t=0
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

trap 'echo; echo "interrotto"; pulisci; exit 130' INT TERM

DATI="${DATI:-analisi/dati/da_ordinare}"   # vedi analisi/dati/README.md
mkdir -p "$DATI"

if [ "$#" -eq 0 ]; then
    echo "uso: $0 <seed> [<seed> ...]"
    exit 1
fi

for seed in "$@"; do
    nome="quadrato_$(printf '%02d' "$seed")"
    dest="$DATI/$nome"
    log="$DATI/$nome.log"

    if [ -e "$dest" ]; then
        echo "[$nome] esiste gia', salto"
        continue
    fi

    echo "=== $nome (noise_seed $seed) ==="
    pulisci
    # guardia contro gli orfani: dopo la pulizia non deve sopravvivere nessun
    # processo del progetto, altrimenti la prova girerebbe accanto a nodi vecchi
    # (es. un secondo controllore che comanda /cmd_vel)
    orfani=$(vivi)
    if [ -n "$orfani" ]; then
        echo "    processi del progetto ancora vivi dopo la pulizia: prova annullata"
        echo "$orfani" | sed 's/^/        /'
        exit 1
    fi
    : > "$log"

    ros2 launch limo_wf_bringup sim.launch.py \
        noise_seed:="$seed" headless:=True rviz:=false slam:=false >>"$log" 2>&1 </dev/null &
    launch_pid=$!

    # Si aspetta un MESSAGGIO, non la semplice presenza del topic: un nodo
    # fantasma nel grafo fa comparire il topic, ma non pubblica niente.
    echo -n "    avvio"
    inizio=$SECONDS
    until timeout 5 ros2 topic echo --once /odom_noisy >/dev/null 2>&1 </dev/null; do
        echo -n "."
        sleep 1
        if [ $((SECONDS - inizio)) -ge "$TIMEOUT_AVVIO" ]; then
            echo " la sim non e' partita"
            tail -15 "$log"
            ferma "$launch_pid"; pulisci
            exit 1
        fi
    done
    until timeout 5 ros2 topic echo --once /odometry/filtered >/dev/null 2>&1 </dev/null; do
        echo -n "."
        sleep 1
        if [ $((SECONDS - inizio)) -ge "$TIMEOUT_AVVIO" ]; then
            echo " l'EKF non pubblica"
            tail -15 "$log"
            ferma "$launch_pid"; pulisci
            exit 1
        fi
    done
    sleep 4            # margine perche' il robot si assesti a terra
    echo " ok"

    ros2 bag record -o "$dest" /odom /odom_noisy /odom_icr /imu /imu_noisy /odometry/filtered >>"$log" 2>&1 </dev/null &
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

    echo "    percorso in corso..."
    if ! timeout "$TIMEOUT_PERCORSO" \
            ros2 run limo_wf_sim square_drive_test.py >>"$log" 2>&1 </dev/null; then
        echo "    percorso fallito o scaduto:"
        tail -8 "$log"
    fi
    sleep 1

    ferma "$bag_pid"
    ferma "$launch_pid"
    pulisci

    echo "    esportazione"
    ros2 run limo_wf_sim export_bag.py "$dest"
    echo
done

echo "tutte le prove completate."
echo "verifica:  wc -l $DATI/quadrato_*/*_odom*.csv"
echo "i due file di ogni prova devono avere lo stesso numero di righe."