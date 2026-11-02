#!/bin/sh
# send.sh: for driving the bridge from a shell (Git Bash, WSL, or a VM that sees this folder).
# Appends commands to in.txt and prints what comes back until each is answered.
# usage: sh send.sh [-t seconds] '$I' 'G1X10F1500' ...
T=20; if [ "$1" = "-t" ]; then T=$2; shift 2; fi
n0=$(wc -l < out.log)
want=0
for c in "$@"; do printf '%s\n' "$c" >> in.txt; case "$c" in '?'|'!'|'~'|'^X'|'^CLEAR') ;; *) want=$((want+1));; esac; done
end=$(( $(date +%s) + T ))
while [ $(date +%s) -lt $end ]; do
  got=$(tail -n +$((n0+1)) out.log | grep -c -E '< (ok|error)')
  [ "$got" -ge "$want" ] && [ "$want" -gt 0 ] && break
  sleep 0.3
done
sleep 0.4
tail -n +$((n0+1)) out.log
