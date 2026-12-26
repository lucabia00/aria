#!/bin/bash
# Uso: prepara.sh <cartella compilata> <cartella nuova del sito> <boot_app0.bin>
# Crea versione.txt (letto dal monitor), il file dell'aggiornamento e la pagina per la prima installazione.
set -euo pipefail
da=$1 a=$2 boot=$3
V=$(sed -n 's/^#define VERSIONE "\([0-9.]*\)".*/\1/p' monitor_aria/programma.cpp)
[[ $V =~ ^[0-9]+\.[0-9]+(\.[0-9]+)?$ && ${#V} -le 8 ]] || { echo "VERSIONE non valida: '$V'"; exit 1; }
N=$(head -1 novita.txt)
[ ${#N} -le 60 ] || { echo "novita.txt: al massimo 60 caratteri"; exit 1; }
F=$da/monitor_aria.ino.bin
B=$(stat -c %s "$F")
[ "$B" -le 3145728 ] || { echo "Troppo grande: $B byte"; exit 1; }
grep -q "@aria-espink36" "$F" || { echo "Manca la marca nel file"; exit 1; }
mkdir -p "$a"
cp sito/* "$a/"
cp "$F" "$a/aria-$V.bin"
cp "$da/monitor_aria.ino.bootloader.bin" "$a/bootloader.bin"
cp "$da/monitor_aria.ino.partitions.bin" "$a/partitions.bin"
cp "$boot" "$a/boot_app0.bin"
printf 'aria\n%s\n%s\n%s\n%s\n' "$V" "$B" "$(md5sum "$F" | cut -d' ' -f1)" "$N" > "$a/versione.txt"
cat > "$a/manifest.json" <<J
{"name":"aria","version":"$V","new_install_prompt_erase":true,"new_install_improv_wait_time":0,
 "builds":[{"chipFamily":"ESP32-S3","parts":[
  {"path":"bootloader.bin","offset":0},{"path":"partitions.bin","offset":32768},
  {"path":"boot_app0.bin","offset":57344},{"path":"aria-$V.bin","offset":65536}]}]}
J
cat "$a/versione.txt"; ls -l "$a"
