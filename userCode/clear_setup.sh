#!/bin/bash
# Questo script è progettato per essere eseguito in un ambiente Docker
# e per configurare l'ambiente di lavoro per il progetto CARLA.

rm team_code/speed.txt;
rm team_code/speedplot.png;
rm team_code/results/*;
touch team_code/speed.txt;

pkill -9 run_test.sh;