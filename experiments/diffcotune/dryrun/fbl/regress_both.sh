#!/bin/bash
# Stage F2k: the two failed regression tests (S0, S2) as resumable chains in parallel; the FBL queue is NOT started.
cd "$(dirname "$0")"; mkdir -p logs/f2k
./regress_chain.sh S0 > logs/f2k/chain_S0.out 2>&1 & p1=$!
./regress_chain.sh S2 > logs/f2k/chain_S2.out 2>&1 & p2=$!
wait $p1; r1=$?; wait $p2; r2=$?; echo "$(date +%T) chains finished: S0 rc $r1, S2 rc $r2" >> logs/f2k/both.out
