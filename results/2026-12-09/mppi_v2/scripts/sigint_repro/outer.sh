#!/bin/bash
S=$1
setsid bash $S/inner.sh $S orig > $S/orig.log 2>&1 &
wait $!
setsid bash $S/inner.sh $S fix > $S/fix.log 2>&1 &
wait $!
