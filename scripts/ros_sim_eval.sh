#!/usr/bin/env bash
# Simulator-mode benchmark of the ROS stack (no fan): latency and hold quality for 20/35/40 cm. Safe to run remotely.
cd "$(dirname "$0")/.."
for tg in ${@:-20 35 40}; do
  ./scripts/ros_mission.sh $tg 15 --sim 2>&1 | grep "cmd_latency_ms"
  f=$(ls -t logs/ros_${tg}cm_*.csv | head -1)
  python3 - "$f" <<'PY'
import csv,sys,numpy as np
r=list(csv.DictReader(open(sys.argv[1])));t=np.array([float(x["t"]) for x in r]);h=np.array([float(x["height_cm"]) for x in r]);ref=float(r[0]["ref_cm"])
m=np.array([float(x["mode_code"]) for x in r]);act=m!=3  # drop the post-"done" estop fall
tt=t-t[0];tend=tt[act][-1];s=act&(tt>=tend-8)
print("%s ref %.0f last8 mean %.2f sd %.2f RMSE %.2f maxdt %.0fms"%(sys.argv[1].split('/')[-1],ref,h[s].mean(),h[s].std(),np.sqrt(((h[s]-ref)**2).mean()),np.diff(t[act][-300:]).max()*1000))
PY
done
