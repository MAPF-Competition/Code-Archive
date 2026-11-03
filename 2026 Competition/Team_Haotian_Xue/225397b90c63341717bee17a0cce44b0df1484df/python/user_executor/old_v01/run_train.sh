# #!/bin/bash

# ENV_DIR="/home/public/xht/LORR26_xht252/training_envs"
# if [ -z "$(ls -A $ENV_DIR/env_*.json 2>/dev/null)" ]; then
#     echo "⚠️ 找不到 JSON 环境！"
#     exit 1
# fi

# export LD_LIBRARY_PATH=/home/public/xht/miniconda3/envs/lorr26/lib/python3.11/site-packages/nvidia/nvjitlink/lib:$LD_LIBRARY_PATH
# export LD_LIBRARY_PATH=/home/public/xht/miniconda3/envs/lorr26/lib/python3.11/site-packages/nvidia/cusparse/lib:$LD_LIBRARY_PATH

# MAX_EPISODES=10
# EPISODE=1

# while [ $EPISODE -le $MAX_EPISODES ]; do
#     RANDOM_JSON=$(ls $ENV_DIR/env_*.json | shuf -n 1)

#     echo "========================================================="
#     echo "🎮 Episode: $EPISODE / $MAX_EPISODES"
#     echo "🌍 Loading Map: $RANDOM_JSON"
#     echo "========================================================="

#     # 🌟 建议将 SIM_LENGTH 恢复到至少 1000 步以上，否则 RL 模型没法收集到足够的拥堵惩罚反馈
#     SIM_LENGTH=$(shuf -i 3000-20000 -n 1) 
#     COMM_TIME=$(shuf -i 250-5000 -n 1)

#     ./build/lifelong \
#         --prettyPrintJson true \
#         -i $RANDOM_JSON \
#         -o output_train_log.json \
#         --plannerPython false \
#         --schedulerPython false \
#         --executorPython true \
#         -s $SIM_LENGTH \
#         -t $COMM_TIME \
#         -a 100 \
#         --outputScreen 1 \
#         --logFile cpp_engine.log \
#         -d 1 > /dev/null

#     EPISODE=$((EPISODE + 1))
# done

#!/bin/bash

ENV_DIR="/home/public/xht/LORR26_xht252/training_envs"
if [ -z "$(ls -A $ENV_DIR/env_*.json 2>/dev/null)" ]; then
    echo "⚠️ 找不到 JSON 环境！"
    exit 1
fi

export LD_LIBRARY_PATH=/home/public/xht/miniconda3/envs/lorr26/lib/python3.11/site-packages/nvidia/nvjitlink/lib:$LD_LIBRARY_PATH
export LD_LIBRARY_PATH=/home/public/xht/miniconda3/envs/lorr26/lib/python3.11/site-packages/nvidia/cusparse/lib:$LD_LIBRARY_PATH

MAX_EPISODES=1
EPISODE=1

while [ $EPISODE -le $MAX_EPISODES ]; do
    RANDOM_JSON="/home/public/xht/LORR26_xht252/training_envs/env_random-32-32-20_t38.json"

    echo "========================================================="
    echo "🎮 Episode: $EPISODE / $MAX_EPISODES"
    echo "🌍 Loading Map: $RANDOM_JSON"
    echo "========================================================="

    # 将运行时间适当拉长到 1000 步，给予网络充足的学习反馈！
    SIM_LENGTH=$(shuf -i 1000-2000 -n 1)
    COMM_TIME=$(shuf -i 250-5000 -n 1)

    ./build/lifelong \
        --prettyPrintJson true \
        -i $RANDOM_JSON \
        -o output_train_log.json \
        --plannerPython false \
        --schedulerPython false \
        --executorPython true \
        -s $SIM_LENGTH \
        -t $COMM_TIME \
        -a 100 \
        --outputScreen 1 \
        --logFile cpp_engine.log \
        -d 1 > /dev/null

    EPISODE=$((EPISODE + 1))
done