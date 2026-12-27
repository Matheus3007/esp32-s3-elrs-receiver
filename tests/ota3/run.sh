#!/bin/sh
# Our ExpressLRS 3.x support against the real 3.5.5 sources. Usage: run.sh <folder of ExpressLRS 3.5.5>   (git clone --branch 3.5.5 https://github.com/ExpressLRS/ExpressLRS)
E=$(cd "$1/src/lib" && pwd) || exit 1; cd "$(dirname "$0")" || exit 1; o=$(mktemp -d) || exit 1; F=../../firmware/main
sed -n '/^static uint16_t fhss_rand/,/^}/p' $F/targets/esp32/elrs_cmd.h > "$o/fhss_part.h"; grep -q fhss_build "$o/fhss_part.h" || exit 1
I="-Istub -I$E/OTA -I$E/CRC -I$E/FHSS -I$E/FIFO -I$E/CrsfProtocol -I$E/TelemetryProtocol -I$E/StubbornReceiver -I$E/StubbornSender"
D="-DTARGET_TX=1 -DRADIO_SX128X=1 -DRegulatory_Domain_ISM_2400=1"
for f in elrs_ref.cpp $E/OTA/OTA.cpp $E/CRC/crc.cpp $E/FHSS/FHSS.cpp $E/FHSS/random.cpp $E/StubbornReceiver/stubborn_receiver.cpp $E/StubbornSender/stubborn_sender.cpp; do g++ -std=c++17 -O2 -w $D $I -c "$f" -o "$o/$(basename "$f").o" || exit 1; done
gcc -O2 -Wall -Wno-unused-function -Wno-unused-variable -I"$o" -Istub -I$F/elrs -I$F/targets/esp32 -c ota3_test.c -o "$o/test.o" && { echo "#include \"elrs_lora.h\""; echo "#include <string.h>"; awk "/^static uint16_t crc14_tab/{p=1} p{print} /^int elrs_ota4_solve_init/{q=1} q&&/^}/{exit}" $F/elrs/elrs_lora.c; } > "$o/crc_part.c" && gcc -O2 -w -I$F/elrs -c "$o/crc_part.c" -o "$o/lora.o" && g++ "$o"/*.o -o "$o/t" -lm && "$o/t"; s=$?; rm -r "$o"; exit $s