#!/usr/bin/env bash
# Run every scenario and print a summary table.
#   ./run_all.sh            all scenarios (exit 1 if any unexpected failure)
#   ./run_all.sh 03 07      only scenarios whose file name contains 03 or 07
#   FDM=jsbsim ./run_all.sh                       same, on the JSBSim backend (make JSBSIM=1)
#   FDM=jsbsim AIRCRAFT=rascal110 ./run_all.sh    JSBSim with another aircraft model
set -uo pipefail
cd "$(dirname "$0")"
FDM=${FDM:-inhouse}
extra=(); B=build; tag=""
if [ "$FDM" != inhouse ]; then
    B=build-jsbsim; extra+=(--set "fdm $FDM"); tag="-$FDM"
    make -s JSBSIM=1 "$B/openwing_sim" || exit 2
else
    make -s "$B/openwing_sim" || exit 2
fi
if [ -n "${AIRCRAFT:-}" ]; then extra+=(--set "aircraft $AIRCRAFT"); tag="$tag-$AIRCRAFT"; fi
files=()
for f in scenarios/*.scn; do
    if [ $# -eq 0 ]; then files+=("$f"); continue; fi
    for p in "$@"; do [[ "$f" == *"$p"* ]] && files+=("$f") && break; done
done
fail=0; n=0
printf '%-7s %-60s %s\n' RESULT SCENARIO REPORT
for f in "${files[@]}"; do
    name=$(basename "$f" .scn)
    out="out$tag/$name"
    line=$(./$B/openwing_sim -q "${extra[@]}" -o "$out" "$f" | tail -1); code=$?
    n=$((n+1))
    case $code in 0|3|4) ;; *) fail=$((fail+1)) ;; esac
    printf '%-7s %-60s %s\n' "${line%% *}" "${line#*  }" "$out/report.html"
done
echo
if [ $fail -eq 0 ]; then echo "$n scenarios, no unexpected failures (XFAIL = known issue reproduced)"; else echo "$n scenarios, $fail FAILED"; fi
exit $(( fail > 0 ))
