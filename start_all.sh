#!/bin/bash

gnome-terminal -- bash -c "./docker_run_server.sh;"
sleep 5
gnome-terminal -- bash -c "./docker_run_client.sh; exec bash;"
sleep 5
gnome-terminal -- bash -c "docker exec -it carla-client-instance-moan bash; exec bash"