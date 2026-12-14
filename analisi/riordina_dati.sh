#!/usr/bin/env bash
# Riordino di analisi/dati per fase (9/12/2026). Idempotente: quello che e' gia' stato
# spostato viene saltato. Di default mostra soltanto cosa farebbe.
#
#   cd ~/ros2_ws/wall_following_project/analisi
#   bash riordina_dati.sh            # prova a secco: stampa gli spostamenti
#   bash riordina_dati.sh --esegui   # li fa davvero
#
# Non cancella nulla: le cartelle vecchie vengono rimosse solo se sono rimaste vuote.
# Le cartelle nuove possono gia' esistere (con dentro il README.md): il contenuto viene
# spostato dentro, senza sovrascrivere file con lo stesso nome (mv -n).

set -u
cd "$(dirname "$0")/dati" || { echo "cartella dati non trovata"; exit 1; }
ESEGUI=0
[ "${1:-}" = "--esegui" ] && ESEGUI=1

fai() { if [ $ESEGUI = 1 ]; then "$@"; else echo "  $*"; fi; }

# sposta una cartella dentro una destinazione che puo' gia' esistere
sposta_dir() {
    local src=$1 dst=$2
    [ -d "$src" ] || return 0
    echo "$src/  ->  $dst/"
    fai mkdir -p "$dst"
    if [ $ESEGUI = 1 ]; then
        shopt -s dotglob nullglob
        for f in "$src"/*; do
            if [ -e "$dst/$(basename "$f")" ] && [ -d "$f" ]; then
                sposta_dir "$f" "$dst/$(basename "$f")"
            else
                mv -n "$f" "$dst/"
            fi
        done
        shopt -u dotglob nullglob
        rmdir "$src" 2>/dev/null || echo "  ATTENZIONE: $src non vuota, lasciata dov'e'"
    fi
}

sposta_file() {
    local src=$1 dst=$2
    [ -e "$src" ] || return 0
    echo "$src  ->  $dst/"
    fai mkdir -p "$dst"
    fai mv -n "$src" "$dst/"
}

echo "== fase 0: deriva dell'odometria (seed 0)"
for i in 01 02 03 04 05; do
    sposta_dir  fase0_seed0/quadrato_$i      fase0_deriva_odometria/quadrato_$i
    sposta_file fase0_seed0/quadrato_$i.log  fase0_deriva_odometria
done
[ -d fase0_seed0 ] && fai rmdir fase0_seed0 2>/dev/null

echo "== fase 1: campagna del criterio di uscita (12/11)"
for d in fase1_campagna/*/; do
    [ -d "$d" ] || continue
    n=$(basename "$d")
    sposta_dir "fase1_campagna/$n" "fase1_wall_following/campagna_2026-11-12/$n"
done
for f in fase1_campagna/*; do
    [ -e "$f" ] && sposta_file "$f" fase1_wall_following/campagna_2026-11-12
done
[ -d fase1_campagna ] && fai rmdir fase1_campagna 2>/dev/null

echo "== fase 2: EKF"
for i in 01 02 03 04 05; do
    sposta_dir  quadrato_$i      fase2_ekf/quadrati/quadrato_$i
    sposta_file quadrato_$i.log  fase2_ekf/quadrati
done
sposta_file riepilogo_ekf.csv  fase2_ekf/quadrati
sposta_dir  fase2_wf/wf_v040_01  fase2_ekf/giro_wall_following/wf_v040_01
for f in fase2_wf/*; do
    [ -e "$f" ] && sposta_file "$f" fase2_ekf/giro_wall_following
done
[ -d fase2_wf ] && fai rmdir fase2_wf 2>/dev/null

echo "== fase 3: SLAM"
for i in 01 02 03 04 05; do
    sposta_dir  wf_v040_$i      fase3_slam/dataset/wf_v040_$i
    sposta_file wf_v040_$i.log  fase3_slam/dataset
done
sposta_file criterio_uscita_riepilogo.png   fase3_slam/dataset
sposta_file criterio_uscita_riepilogo.json  fase3_slam/dataset
sposta_dir  slam               fase3_slam/replay
sposta_dir  slam_vivo_01       fase3_slam/prova_dal_vivo/slam_vivo_01
sposta_dir  fase3_esperimenti  fase3_slam/rapporto_esperimenti
sposta_dir  fase3_verifica     fase3_slam/rapporto_verifica

echo "== laboratorio"
sposta_dir reale fase6_laboratorio/2026-12-03

echo
if [ $ESEGUI = 1 ]; then
    echo "fatto. Resta in dati/ (dovrebbe esserci solo README.md, le cartelle faseN_ e da_ordinare):"
    ls -1
else
    echo "prova a secco: niente e' stato spostato. Per farlo: bash riordina_dati.sh --esegui"
fi
