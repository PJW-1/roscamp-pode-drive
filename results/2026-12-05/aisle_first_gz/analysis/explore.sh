#!/usr/bin/env bash
for d in aisle_off aisle_on; do
  echo "=== $d"; ls ~/gz_runs/$d; ls ~/gz_runs/$d/legs | head -50; ls ~/gz_runs/$d/f_cart ~/gz_runs/$d/h_block ~/gz_runs/$d/report
done
f=$(ls ~/gz_runs/aisle_on/legs/*.json | head -1); echo "FILE $f"; python3 -c "
import json,sys; d=json.load(open('$f'))
def show(o,p=''):
  if isinstance(o,dict):
    for k,v in o.items():
      if isinstance(v,(dict,)): show(v,p+k+'.')
      elif isinstance(v,list): print(p+k,'list',len(v), repr(v[:2])[:150])
      else: print(p+k,repr(v)[:150])
show(d)"
head -3 ~/gz_runs/aisle_on/report/legs.csv
grep -h "aisle_first:" ~/gz_runs/aisle_on/h_block/launch_*.out | head -20
grep -c "aisle_first:" ~/gz_runs/aisle_*/*/launch_*.out
