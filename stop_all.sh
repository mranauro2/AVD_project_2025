#!/bin/bash

echo "Stopping all Docker containers..."
docker ps

echo "Stopping carla-client-instance-moan..."
docker stop carla-client-instance-moan

echo "Stopping carla_server_moan..."
docker stop carla_server_moan

echo "All Docker containers stopped."
docker ps
