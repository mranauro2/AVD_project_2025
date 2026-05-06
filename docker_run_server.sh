docker run --rm --gpus '"device=0"' --net=bridge -p 6000-6001:6000-6001 --name carla_server_${USER} -d carla /bin/bash ./CarlaUE4.sh -carla-port=6000 -RenderOffScreen
