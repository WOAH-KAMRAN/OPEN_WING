#!/usr/bin/env bash
# Run every scenario and print a summary table.
#   ./run_all.sh            all scenarios (exit 1 if any unexpected failure)
#   ./run_all.sh 03 07      only scenarios whose file name contains 03 or 07
set -uo pipefail
cd "$(dirname "$0")"
make -s build/openwing_sim || exit 2
files=()
for f in scenarios/*.scn; do
    if [ $# -eq 0 ]; then files+=("$f"); continue; fi
    for p in "$@"; do [[ "$f" == *"$p"* ]] && files+=("$f") && break; done
done
fail=0; n=0
printf '%-7s %-60s %s\n' RESULT SCENARIO REPORT
for f in "${files[@]}"; do
    name=$(basename "$f" .scn)
    line=$(./build/openwing_sim -q "$f" | tail -1); code=$?
    n=$((n+1))
    case $code in 0|3|4) ;; *) fail=$((fail+1)) ;; esac
    printf '%-7s %-60s %s\n' "${line%% *}" "${line#*  }" "out/$name/report.html"
done
echo
if [ $fail -eq 0 ]; then echo "$n scenarios, no unexpected failures (XFAIL = known issue reproduced)"; else echo "$n scenarios, $fail FAILED"; fi
exit $(( fail > 0 ))
