#!/bin/bash

# Verifica che l'argomento sia stato passato
if [ -z "$1" ]; then
  echo "Errore: devi specificare un numero di route (NUM_ROUTE)."
  echo "Uso: $0 <NUM_ROUTE>  # dove NUM_ROUTE è un numero tra 0 e 4"
  exit 1
fi

# Salva l'argomento come NUM_ROUTE
NUM_ROUTE=$1

# Verifica che sia un numero intero tra 0 e 4
if ! [[ "$NUM_ROUTE" =~ ^[0-4]$ ]]; then
  echo "Errore: NUM_ROUTE deve essere un numero intero compreso tra 0 e 4 (inclusi)."
  exit 1
fi
export ROUTES=/workspace/team_code/route_${NUM_ROUTE}_avddiem.xml
export REPETITIONS=1
export DEBUG_CHALLENGE=1
export TEAM_AGENT=/workspace/team_code/carla_behavior_agent/basic_autonomous_agent.py
export TEAM_CONFIG=/workspace/team_code/carla_behavior_agent/config_agent_basic.json
export CHALLENGE_TRACK_CODENAME=SENSORS
export CARLA_HOST=172.17.0.2
export CARLA_PORT=6000
export CARLA_TRAFFIC_MANAGER_PORT=8800
export CHECKPOINT_ENDPOINT=/workspace/team_code/results/simulation_results.json
export DEBUG_CHECKPOINT_ENDPOINT=/workspace/team_code/results/live_results.txt
export RESUME=0
export TIMEOUT=60

python3 ${LEADERBOARD_ROOT}/leaderboard/leaderboard_evaluator.py \
--routes=${ROUTES} \
--routes-subset=${ROUTES_SUBSET} \
--repetitions=${REPETITIONS} \
--track=${CHALLENGE_TRACK_CODENAME} \
--checkpoint=${CHECKPOINT_ENDPOINT} \
--debug-checkpoint=${DEBUG_CHECKPOINT_ENDPOINT} \
--agent=${TEAM_AGENT} \
--agent-config=${TEAM_CONFIG} \
--debug=${DEBUG_CHALLENGE} \
--record=${RECORD_PATH} \
--resume=${RESUME} \
--host=${CARLA_HOST} \
--port=${CARLA_PORT} \
--timeout=${TIMEOUT} \
--traffic-manager-port=${CARLA_TRAFFIC_MANAGER_PORT} 
