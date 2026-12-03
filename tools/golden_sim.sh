#!/bin/bash
# (v0.8.157) The golden check of the whole chain (the TV's receiver and screen included, which
# the engine's `golden_dump` leaves out): runs simtest over a set of systems, patches and
# receiver settings and writes, per scenario, the chain hash (the TV's input), the md5 of the
# decoded frame (--out), of the screen's picture (--screen --out) and of the TV's raw input per
# frame (DUMP). Usage: golden_sim.sh SIMTEST OUT.txt — compare two OUT files with diff.
# (A file scenario's chain hash includes the file's sound, read by its own thread: on a machine
# under heavy load it can arrive a frame late. When only such a `chain=` differs while dec,
# dump and screen match, re-run that scenario before calling it a difference.)
SIM=$1; OUT=$2; T=$(mktemp -d)
F=${GOLDEN_SIM_FRAMES:-8}
run() {  # name, simtest args...
  local name=$1; shift
  DUMP=$T/dump.raw "$SIM" --frames $F --out $T/dec.ppm "$@" > $T/log.txt 2>&1
  local ch=$(grep -o "chain hash [0-9a-f]*" $T/log.txt | awk '{print $3}')
  local d1=$(md5sum < $T/dec.ppm | cut -c1-16); local d2=$(md5sum < $T/dump.raw | cut -c1-16)
  "$SIM" --frames $F --screen --out $T/scr.ppm "$@" > /dev/null 2>&1
  local s1=$(md5sum < $T/scr.ppm | cut -c1-16)
  echo "$name chain=$ch dec=$d1 dump=$d2 screen=$s1"
}
{
for sys in NTSC-M NTSC-J NTSC-4.43 PAL-B/G PAL-I PAL-M PAL-N SECAM-B/G SECAM-D/K SECAM-L; do
  run "sys:$sys" --sys "$sys"
done
for yc in 0 1 2 3 4 5; do run "ntsc yc=$yc" --dec yc=$yc; run "pal yc=$yc" --sys PAL-B/G --dec yc=$yc; done
for dm in 1 2 3 4; do run "ntsc demod=$dm" --dec demod=$dm; done
run "ntsc digital sync" --dec sync_mode=0
run "ntsc abl+peaking" --dec abl=1 --dec peaking=1.5
run "ntsc clamp=1" --dec clamp=1
run "ntsc clamp=2" --dec clamp=2
run "ntsc flesh" --dec ft_mode=2
run "pal chroma_avg=0" --sys PAL-B/G --dec chroma_avg=0
run "ntsc interlaced source" --set src.timing=1
run "zone plate" --set src.pattern=16
run "pal moving zone plate" --sys PAL-B/G --set src.pattern=17
run "pm5544 tone" --set src.pattern=3 --set src.tone=1
[ -n "$GOLDEN_PATCH" ] && run "demo patch" --patch "$GOLDEN_PATCH"
# a streamed file through the framer (GOLDEN_MEDIA: a folder with clip720.mp4, clip480.mp4)
M=${GOLDEN_MEDIA:-./media}
if [ -f "$M/clip720.mp4" ]; then
  run "file 720p" --file "$M/clip720.mp4"
  run "file 720p interlaced" --file "$M/clip720.mp4" --set src.timing=1
  run "file 720p film" --file "$M/clip720.mp4" --set src.timing=2
  run "file 480p 25fps PAL" --sys PAL-B/G --file "$M/clip480.mp4"
fi
} > "$OUT"
rm -rf $T
