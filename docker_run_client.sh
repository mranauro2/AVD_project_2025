docker run --rm \
        -v $(pwd)/userCode/:/workspace/team_code/ \
        --network=bridge \
        --name carla-client-instance-${USER} \
        -p 8800:8800\
        -p 9800:9800 \
        -it carla-client \
        /bin/bash
