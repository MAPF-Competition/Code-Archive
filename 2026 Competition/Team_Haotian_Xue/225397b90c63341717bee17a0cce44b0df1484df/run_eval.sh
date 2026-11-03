#!/bin/bash
export LD_LIBRARY_PATH=/home/public/xht/miniconda3/envs/lorr26/lib/python3.11/site-packages/nvidia/nvjitlink/lib:$LD_LIBRARY_PATH
export LD_LIBRARY_PATH=/home/public/xht/miniconda3/envs/lorr26/lib/python3.11/site-packages/nvidia/cusparse/lib:$LD_LIBRARY_PATH

MAX_EPISODES=1
EPISODE=1

while [ $EPISODE -le $MAX_EPISODES ]; do
    RANDOM_JSON="/home/public/xht/LORR26_xht252/data/fulfill-example_2500.json"

    echo "========================================================="
    echo "🎮 Episode: $EPISODE / $MAX_EPISODES"
    echo "🌍 Loading Map: $RANDOM_JSON"
    echo "========================================================="

    # 将运行时间适当拉长到 1000 步，给予网络充足的学习反馈！
    SIM_LENGTH=3000
    COMM_TIME=$(shuf -i 250-5000 -n 1)

    ./build/lifelong \
        --prettyPrintJson true \
        -i $RANDOM_JSON \
        -o output_train_log.json \
        --plannerPython true \
        --schedulerPython true \
        --executorPython true \
        -s $SIM_LENGTH \
        -t $COMM_TIME \
        -a 100 \
        --outputScreen 1 \
        --logFile cpp_engine.log \
        -d 1 > /dev/null

    EPISODE=$((EPISODE + 1))
done