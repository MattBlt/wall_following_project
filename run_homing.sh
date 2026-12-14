#!/usr/bin/env bash
#
# Prove dell'homing (fase 5, legge di Aicardi et al. 1994), in Gazebo.
#
#   bash run_homing.sh                       # 5 prove: 1 giro, poi homing automatico
#   PROVE=3 GIRI=2 bash run_homing.sh
#   TASTO=40 bash run_homing.sh              # homing chiesto a meta' giro, 40 s dopo la
#                                            # partenza (come premere H): percorso sulla
#                                            # mappa, poi aggancio con la legge di Aicardi
#
# Per ogni prova: sim pulita (headless) con SLAM, partenza automatica di lap_counter
# (laps:=GIRI), homing a fine giri oppure su /homing_cmd dopo TASTO secondi; si aspetta che
# /homing_status dica fatto o fallito, poi si chiude.
# La bag contiene /odom (in Gazebo e' la posa vera) per misurare l'errore vero di
# riposizionamento, che lo SLAM non puo' vedere: analisi/homing.py.
#
# Uscita in $DATI (default analisi/dati/fase5_homing/<data>): homing_NN/ e homing_NN.log
# (con TASTO: homing_tasto_NN)

set +u    # gli script di setup di ROS usano variabili non definite (niente 'set -m', vedi run_wf.sh)

WS="${WS:-$HOME/ros2_ws/wall_following_project}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
PROVE="${PROVE:-5}"
GIRI="${GIRI:-1}"
DATI="${DATI:-analisi/dati/fase5_homing/$(date +%F)}"
TASTO="${TASTO:-}"           # s dopo la partenza a cui chiedere l'homing (vuoto: a fine giri)
TIMEOUT_AVVIO=120       # s per vedere la TF map -> base_link
GRAZIA=10
GIRO_A_040=105          # s per un giro a 0.40 m/s
TOPIC="/scan /wall_info /cmd_vel /odom /odom_noisy /imu_noisy /odometry/filtered /odom_icr /tf /tf_static /clock /start_pose /laps_done /laps_completed /homing_status /homing_cmd /homing_percorso /homing_manovra /yaw_yield_estimate /map"

PROCESSI=(gzserver gzclient "gz camera" wall_follow_controller wall_detection lap_counter
          lib/limo_wf/homing lib/limo_wf/odom_icr odom_noise imu_noise ekf_node slam_toolbox_node rviz2
          twist_watchdog robot_state_publisher joint_state_publisher)

cd "$WS" || { echo "workspace non trovato: $WS"; exit 1; }
source "$ROS_SETUP"
source "$WS/install/setup.bash"
mkdir -p "$DATI"

vivi() {
    local p pid
    for p in "${PROCESSI[@]}"; do
        for pid in $(pgrep -f -- "$p" 2>/dev/null); do
            case "$(ps -o stat= -p "$pid" 2>/dev/null)" in Z*|"") continue ;; esac
            echo "$pid $(ps -o args= -p "$pid" 2>/dev/null)"
        done
    done | sort -u
}
pulisci() {
    local p t=0
    for p in "${PROCESSI[@]}"; do pkill -9 -f -- "$p" >/dev/null 2>&1; done
    while [ -n "$(vivi)" ]; do sleep 1; t=$((t + 1)); [ "$t" -ge 10 ] && break; done
    ros2 daemon stop >/dev/null 2>&1
    sleep 2
}
ferma() {
    local pid=$1 t=0
    kill -INT "$pid" 2>/dev/null || return 0
    while kill -0 "$pid" 2>/dev/null; do
        sleep 1; t=$((t + 1))
        if [ "$t" -ge "$GRAZIA" ]; then kill -9 "$pid" 2>/dev/null; break; fi
    done
    wait "$pid" 2>/dev/null
}
stato_homing() {
    timeout 4 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
        /homing_status std_msgs/msg/String 2>/dev/null </dev/null | awk '/data:/ { print $2 }' | tr -d "'\""
}
trap 'echo; echo "interrotto"; ferma "$bag_pid"; ferma "$launch_pid"; pulisci; exit 130' INT TERM

limite=$(awk -v g="$GIRI" -v t="$GIRO_A_040" 'BEGIN { printf "%d", g * t * 1.5 + 180 }')
echo "== $PROVE prove, $GIRI giri ciascuna, al massimo ${limite} s per prova, uscita in $DATI"

for k in $(seq 1 "$PROVE"); do
    if [ -n "$TASTO" ]; then nome=$(printf "homing_tasto_%02d" "$k"); else nome=$(printf "homing_%02d" "$k"); fi
    dest="$DATI/$nome"
    log="$DATI/$nome.log"
    if [ -e "$dest" ]; then echo "[$nome] esiste gia', salto"; continue; fi
    echo "=== $nome (seed $k)"
    pulisci
    orfani=$(vivi)
    if [ -n "$orfani" ]; then echo "processi sopravvissuti alla pulizia:"; echo "$orfani"; exit 1; fi
    {
        echo "data:     $(date '+%F %T')"
        echo "commit:   $(git rev-parse --short HEAD)"
        echo "giri:     $GIRI   seed: $k   tasto: ${TASTO:-no (a fine giri)}"
    } > "$log"

    # la registrazione parte prima del launch: la posa di partenza e' pubblicata appena
    # lo SLAM e' pronto, e /start_pose e' latched comunque
    # shellcheck disable=SC2086
    ros2 bag record -o "$dest" $TOPIC >>"$log" 2>&1 </dev/null &
    bag_pid=$!
    sleep 3
    ros2 launch limo_wf_bringup sim.launch.py \
        headless:=True noise_seed:="$k" rviz:=false laps:="$GIRI" >>"$log" 2>&1 </dev/null &
    launch_pid=$!

    inizio=$SECONDS
    t_giro=""
    esito=""
    chiesto=""
    echo -n "    in corso"
    while [ $((SECONDS - inizio)) -lt "$limite" ]; do
        sleep 5
        echo -n "."
        if [ -n "$TASTO" ] && [ -z "$chiesto" ]; then
            # TASTO secondi dopo la partenza dei giri (la prima /start_pose latched)
            if [ -z "$t_giro" ] && timeout 4 ros2 topic echo --once --qos-durability transient_local \
                    --qos-reliability reliable /start_pose geometry_msgs/msg/PoseStamped \
                    >/dev/null 2>&1 </dev/null; then
                t_giro=$SECONDS
            fi
            if [ -n "$t_giro" ] && [ $((SECONDS - t_giro)) -ge "$TASTO" ]; then
                ros2 topic pub --once /homing_cmd std_msgs/msg/String "{data: start}" >>"$log" 2>&1 </dev/null
                echo -n "H"
                chiesto=1
            fi
        fi
        s=$(stato_homing)
        case "$s" in
            fatto|fallito) esito=$s; break ;;
        esac
        if ! kill -0 "$launch_pid" 2>/dev/null; then esito="launch_morto"; break; fi
    done
    [ -z "$esito" ] && esito="timeout"
    echo " $esito ($((SECONDS - inizio)) s)"
    echo "esito:    $esito" >> "$log"
    sleep 3            # qualche secondo a robot fermo dentro la bag

    ferma "$bag_pid"
    ferma "$launch_pid"
    pulisci
    grep -E "partenza in|homing verso|piano:|fase:|ripianifica|homing completato|homing non riuscito|homing fallito|giro .* completato" "$log" \
        | sed 's/^/    /'
done
echo
echo "Analisi (errore vero, dalla posa di Gazebo):"
echo "  cd analisi && env -u PYTHONPATH uv run homing.py ${DATI#analisi/}/homing_*/"
