for f in $(ls -d $HOME/gz_runs/r1214/*/h4/*_on $HOME/gz_runs/r1214/final_h4_wentry_* 2>/dev/null); do
  [ -f $f/fleet_record.jsonl ] || continue
  st=$(grep -c '"code": "CLEAN_STUCK"' $f/fleet_record.jsonl)
  ho=$(grep -c '"code": "CLEAN_HOME"' $f/fleet_record.jsonl)
  sh=$(grep -c '"code": "DOCKED".*OUTBOUND' $f/fleet_record.jsonl)
  v=$(python3 -c "import json;j=json.load(open('$f/fh4.json'));print(j.get('verdict') or [k for k,v in j['items'].items() if v is False])" 2>/dev/null)
  echo "$(echo $f | sed "s|$HOME/gz_runs/r1214/||") stuck $st home $ho shipped $sh fh4 ${v:-none}"
done
