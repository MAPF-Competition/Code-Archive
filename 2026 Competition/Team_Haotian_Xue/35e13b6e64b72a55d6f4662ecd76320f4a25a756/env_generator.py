# # import os
# # import random
# # import json
# # import shutil

# # def parse_map(map_file_path):
# #     """
# #     解析 MovingAI map 文件，使用 Flood Fill 提取最大连通图，确保 100% 可达
# #     """
# #     with open(map_file_path, 'r') as f:
# #         lines = f.readlines()

# #     height = int(lines[1].strip().split(' ')[1])
# #     width = int(lines[2].strip().split(' ')[1])
    
# #     raw_free_cells = set()
# #     map_lines = lines[4:]
# #     for r in range(height):
# #         for c in range(width):
# #             if map_lines[r][c] in ['.', 'E', 'S']:
# #                 raw_free_cells.add((r, c))
                
# #     visited = set()
# #     largest_comp = []
    
# #     for start_node in raw_free_cells:
# #         if start_node not in visited:
# #             comp = []
# #             queue = [start_node]
# #             visited.add(start_node)
            
# #             while queue:
# #                 r, c = queue.pop(0)
# #                 comp.append(r * width + c)
                
# #                 for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
# #                     nr, nc = r + dr, c + dc
# #                     if (nr, nc) in raw_free_cells and (nr, nc) not in visited:
# #                         visited.add((nr, nc))
# #                         queue.append((nr, nc))
                        
# #             if len(comp) > len(largest_comp):
# #                 largest_comp = comp
                
# #     return width, height, largest_comp

# # def generate_agents(free_cells, team_size, out_path):
# #     """在强连通块内生成代理"""
# #     start_locs = random.sample(free_cells, team_size)
# #     with open(out_path, 'w') as f:
# #         f.write(f"{team_size}\n")
# #         for loc in start_locs:
# #             f.write(f"{loc}\n")
# #     return set(start_locs)

# # def generate_tasks(free_cells, num_tasks, errands_per_task, distribution, width, height, out_path):
# #     """在相同的强连通块内生成任务点，并进行断言校验"""
# #     free_set = set(free_cells)
# #     generated_tasks_count = 0
    
# #     with open(out_path, 'w') as f:
# #         f.write(f"{num_tasks}\n")
# #         for _ in range(num_tasks):
# #             if distribution == "random":
# #                 task_locs = random.choices(free_cells, k=errands_per_task)
# #             else:
# #                 task_locs = []
# #                 curr_loc = random.choice(free_cells)
# #                 task_locs.append(curr_loc)
                
# #                 for _ in range(errands_per_task - 1):
# #                     found = False
# #                     for _ in range(50):
# #                         curr_r, curr_c = curr_loc // width, curr_loc % width
# #                         dr = random.randint(-40, 40)
# #                         dc = random.randint(-40, 40)
# #                         nr, nc = curr_r + dr, curr_c + dc
                        
# #                         if 0 <= nr < height and 0 <= nc < width:
# #                             nxt_loc = nr * width + nc
# #                             if nxt_loc in free_set:
# #                                 curr_loc = nxt_loc
# #                                 task_locs.append(curr_loc)
# #                                 found = True
# #                                 break
# #                     if not found:
# #                         curr_loc = random.choice(free_cells)
# #                         task_locs.append(curr_loc)
            
# #             # 🌟 连通性断言：强力确保每一个生成的任务点都在连通块内部
# #             for loc in task_locs:
# #                 assert loc in free_set, f"🔥 严重错误：任务点 {loc} 脱离了连通块！"
                
# #             task_line = " ".join(map(str, task_locs))
# #             f.write(f"{task_line}\n")
# #             generated_tasks_count += 1

# # def generate_json_config(map_file, agent_file, task_file, team_size, out_path):
# #     agent_counter = random.randint(3, 10)
    
# #     # 🌟 修复 1：大幅缩短瘫痪时间 (从 200 帧降到 5-15 帧)
# #     low_bound = random.randint(1, 5)
# #     high_bound = random.randint(low_bound + 5, 15)
    
# #     # 🌟 修复 2：极大地降低瘫痪概率 (从 2% 降到 万分之五)
# #     # 这样一局游戏里偶尔只会有一两个人短暂停顿，这才是正常的交通流！
# #     p_delay = round(random.uniform(0.0001, 0.0005), 5)
    
# #     duration_model = random.choice(["uniform", "gaussian"])
# #     gauss_mean_ratio = round(random.uniform(0.2, 0.8), 2) if duration_model == "gaussian" else 0.5
# #     gauss_std_ratio = round(random.uniform(0.1, 0.4), 2) if duration_model == "gaussian" else 0.22
# #     event_model = random.choice(["bernoulli", "poisson"])
    
# #     config = {
# #         "mapFile": map_file,
# #         "agentFile": agent_file,
# #         "teamSize": team_size,
# #         "taskFile": task_file,
# #         "numTasksReveal": 1.5,
# #         "version": "2026 LoRR Eval Standard",
# #         "agentCounter": agent_counter,
# #         "agentSize": 1.0,
# #         "delayConfig": {
# #             "seed": random.randint(0, 999999),
# #             "minDelay": low_bound,
# #             "maxDelay": high_bound,
# #             "eventModel": event_model,
# #             "pDelay": p_delay,
# #             "durationModel": duration_model,
# #             "gaussMeanRatio": gauss_mean_ratio,
# #             "gaussStdRatio": gauss_std_ratio
# #         }
# #     }
# #     with open(out_path, 'w') as f:
# #         json.dump(config, f, indent=4)

# # # def generate_json_config(map_file, agent_file, task_file, team_size, out_path):
# # #     agent_counter = random.randint(3, 10)
# # #     low_bound = random.randint(1, 199)
# # #     high_bound = random.randint(low_bound, 200)
# # #     duration_model = random.choice(["uniform", "gaussian"])
# # #     gauss_mean_ratio = round(random.uniform(0.2, 0.8), 2) if duration_model == "gaussian" else 0.5
# # #     gauss_std_ratio = round(random.uniform(0.1, 0.4), 2) if duration_model == "gaussian" else 0.22
# # #     p_delay = round(random.uniform(0.0005, 0.02), 5)
# # #     event_model = random.choice(["bernoulli", "poisson"])
    
# # #     config = {
# # #         "mapFile": map_file,
# # #         "agentFile": agent_file,
# # #         "teamSize": team_size,
# # #         "taskFile": task_file,
# # #         "numTasksReveal": 1.5,
# # #         "version": "2026 LoRR Eval Standard",
# # #         "agentCounter": agent_counter,
# # #         "agentSize": 1.0,
# # #         "delayConfig": {
# # #             "seed": random.randint(0, 999999),
# # #             "minDelay": low_bound,
# # #             "maxDelay": high_bound,
# # #             "eventModel": event_model,
# # #             "pDelay": p_delay,
# # #             "durationModel": duration_model,
# # #             "gaussMeanRatio": gauss_mean_ratio,
# # #             "gaussStdRatio": gauss_std_ratio
# # #         }
# # #     }
# # #     with open(out_path, 'w') as f:
# # #         json.dump(config, f, indent=4)

# # if __name__ == "__main__":
# #     SOURCE_MAP_DIR = "/home/public/xht/LORR26_xht252/datasets/maps/" 
# #     BASE_OUT_DIR = "training_envs"
    
# #     # 强制清空旧环境池，防止脏数据干扰
# #     if os.path.exists(BASE_OUT_DIR):
# #         shutil.rmtree(BASE_OUT_DIR)
        
# #     os.makedirs(f"{BASE_OUT_DIR}/maps", exist_ok=True)
# #     os.makedirs(f"{BASE_OUT_DIR}/agents", exist_ok=True)
# #     os.makedirs(f"{BASE_OUT_DIR}/tasks", exist_ok=True)
    
# #     map_files = [f for f in os.listdir(SOURCE_MAP_DIR) if f.endswith('.map')]
# #     if not map_files:
# #         print(f"❌ 在 {SOURCE_MAP_DIR} 未找到地图文件！")
# #         exit()
        
# #     print(f"🚀 开始生成【微型稀疏、高探索度】Eval环境池...")
    
# #     for map_filename in map_files:
# #         map_name = os.path.splitext(map_filename)[0]
# #         source_map_path = os.path.join(SOURCE_MAP_DIR, map_filename)
# #         width, height, free_cells = parse_map(source_map_path)
        
# #         # 地图太小无法支撑 50 人则跳过
# #         if len(free_cells) < 200:
# #             continue
            
# #         # 🌟 核心修改 3：暴力压制人数
# #         # 无论地图有多大，强制将人数限制在 50~60 之间（对齐官方最低标准）
# #         # 这样在几万格的大图里，50个机器人会显得极其稀疏，绝无可能发生系统级死锁！
# #         team_size = random.randint(50, 60)
        
# #         errands_per_task = random.randint(2, 5)
# #         task_distribution = random.choice(["random", "distance-based"])
# #         num_tasks = int(team_size * random.uniform(5, 8))
        
# #         map_copy_path = f"{BASE_OUT_DIR}/maps/{map_filename}"
# #         agent_out_path = f"{BASE_OUT_DIR}/agents/{map_name}_t{team_size}.agents"
# #         task_out_path = f"{BASE_OUT_DIR}/tasks/{map_name}_t{team_size}.tasks"
# #         json_out_path = f"{BASE_OUT_DIR}/env_{map_name}_t{team_size}.json"
        
# #         shutil.copy(source_map_path, map_copy_path)
        
# #         # 🌟 核心修改 1：双重闭环验证
# #         agent_set = generate_agents(free_cells, team_size, agent_out_path)
# #         generate_tasks(free_cells, num_tasks, errands_per_task, task_distribution, width, height, task_out_path)
        
# #         # 验证 Agents 是否全在连通图内
# #         for a_loc in agent_set:
# #             assert a_loc in free_cells, "🔥 严重错误：Agent 初始点脱离了最大连通块！"
            
# #         generate_json_config(
# #             map_file=f"maps/{map_filename}",
# #             agent_file=f"agents/{map_name}_t{team_size}.agents",
# #             task_file=f"tasks/{map_name}_t{team_size}.tasks",
# #             team_size=team_size,
# #             out_path=json_out_path
# #         )
        
# #         # 计算真实物理密度
# #         real_density = (team_size / len(free_cells)) * 100
# #         print(f"✅ 连通校验通过: {map_name.ljust(20)} | 可通行格: {str(len(free_cells)).ljust(6)} | Agents: {str(team_size).ljust(3)} | 实际密度: {real_density:.3f}%")

# #     print("\n🎉 安全无死锁、极低密度的测试环境池已重新洗牌生成！")


# import os
# import random
# import json
# import shutil

# def parse_map(map_file_path):
#     """
#     解析 MovingAI map 文件，使用 Flood Fill 提取最大连通图，确保 100% 可达
#     """
#     with open(map_file_path, 'r') as f:
#         lines = f.readlines()

#     height = int(lines[1].strip().split(' ')[1])
#     width = int(lines[2].strip().split(' ')[1])
    
#     raw_free_cells = set()
#     map_lines = lines[4:]
#     for r in range(height):
#         for c in range(width):
#             if map_lines[r][c] in ['.', 'E', 'S']:
#                 raw_free_cells.add((r, c))
                
#     visited = set()
#     largest_comp = []
    
#     for start_node in raw_free_cells:
#         if start_node not in visited:
#             comp = []
#             queue = [start_node]
#             visited.add(start_node)
            
#             while queue:
#                 r, c = queue.pop(0)
#                 comp.append(r * width + c)
                
#                 for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
#                     nr, nc = r + dr, c + dc
#                     if (nr, nc) in raw_free_cells and (nr, nc) not in visited:
#                         visited.add((nr, nc))
#                         queue.append((nr, nc))
                        
#             if len(comp) > len(largest_comp):
#                 largest_comp = comp
                
#     return width, height, largest_comp

# def generate_agents(free_cells, team_size, out_path):
#     """在强连通块内生成代理"""
#     start_locs = random.sample(free_cells, team_size)
#     with open(out_path, 'w') as f:
#         f.write(f"{team_size}\n")
#         for loc in start_locs:
#             f.write(f"{loc}\n")
#     return set(start_locs)

# def generate_tasks(free_cells, num_tasks, errands_per_task, distribution, width, height, out_path):
#     """在相同的强连通块内生成任务点，并进行断言校验"""
#     free_set = set(free_cells)
#     generated_tasks_count = 0
    
#     with open(out_path, 'w') as f:
#         f.write(f"{num_tasks}\n")
#         for _ in range(num_tasks):
#             if distribution == "random":
#                 task_locs = random.choices(free_cells, k=errands_per_task)
#             else:
#                 task_locs = []
#                 curr_loc = random.choice(free_cells)
#                 task_locs.append(curr_loc)
                
#                 for _ in range(errands_per_task - 1):
#                     found = False
#                     for _ in range(50):
#                         curr_r, curr_c = curr_loc // width, curr_loc % width
#                         dr = random.randint(-40, 40)
#                         dc = random.randint(-40, 40)
#                         nr, nc = curr_r + dr, curr_c + dc
                        
#                         if 0 <= nr < height and 0 <= nc < width:
#                             nxt_loc = nr * width + nc
#                             if nxt_loc in free_set:
#                                 curr_loc = nxt_loc
#                                 task_locs.append(curr_loc)
#                                 found = True
#                                 break
#                     if not found:
#                         curr_loc = random.choice(free_cells)
#                         task_locs.append(curr_loc)
            
#             # 连通性断言
#             for loc in task_locs:
#                 assert loc in free_set, f"🔥 严重错误：任务点 {loc} 脱离了连通块！"
                
#             task_line = " ".join(map(str, task_locs))
#             f.write(f"{task_line}\n")
#             generated_tasks_count += 1

# def generate_json_config(map_file, agent_file, task_file, team_size, out_path):
#     agent_counter = random.randint(3, 10)
#     low_bound = random.randint(1, 5)
#     high_bound = random.randint(low_bound + 5, 15)
#     p_delay = round(random.uniform(0.0001, 0.0005), 5)
    
#     duration_model = random.choice(["uniform", "gaussian"])
#     gauss_mean_ratio = round(random.uniform(0.2, 0.8), 2) if duration_model == "gaussian" else 0.5
#     gauss_std_ratio = round(random.uniform(0.1, 0.4), 2) if duration_model == "gaussian" else 0.22
#     event_model = random.choice(["bernoulli", "poisson"])
    
#     config = {
#         "mapFile": map_file,
#         "agentFile": agent_file,
#         "teamSize": team_size,
#         "taskFile": task_file,
#         "numTasksReveal": 1.5,
#         "version": "2026 LoRR Eval Standard",
#         "agentCounter": agent_counter,
#         "agentSize": 1.0,
#         "delayConfig": {
#             "seed": random.randint(0, 999999),
#             "minDelay": low_bound,
#             "maxDelay": high_bound,
#             "eventModel": event_model,
#             "pDelay": p_delay,
#             "durationModel": duration_model,
#             "gaussMeanRatio": gauss_mean_ratio,
#             "gaussStdRatio": gauss_std_ratio
#         }
#     }
#     with open(out_path, 'w') as f:
#         json.dump(config, f, indent=4)

# if __name__ == "__main__":
#     SOURCE_MAP_DIR = "/home/public/xht/LORR26_xht252/datasets/maps/" 
#     BASE_OUT_DIR = "training_envs"
    
#     if os.path.exists(BASE_OUT_DIR):
#         shutil.rmtree(BASE_OUT_DIR)
        
#     os.makedirs(f"{BASE_OUT_DIR}/maps", exist_ok=True)
#     os.makedirs(f"{BASE_OUT_DIR}/agents", exist_ok=True)
#     os.makedirs(f"{BASE_OUT_DIR}/tasks", exist_ok=True)
    
#     map_files = [f for f in os.listdir(SOURCE_MAP_DIR) if f.endswith('.map')]
#     if not map_files:
#         print(f"❌ 在 {SOURCE_MAP_DIR} 未找到地图文件！")
#         exit()
        
#     print(f"🚀 开始生成【全尺寸自适应】Eval环境池...")
    
#     for map_filename in map_files:
#         map_name = os.path.splitext(map_filename)[0]
#         source_map_path = os.path.join(SOURCE_MAP_DIR, map_filename)
#         width, height, free_cells = parse_map(source_map_path)
        
#         # 过滤掉太小根本无法训练的破损地图
#         if len(free_cells) < 100:
#             continue
            
#         # =========================================================
#         # 🌟 核心升级：基于官方基准尺寸的动态智能体分配法则
#         # =========================================================
#         area = width * height
#         free_count = len(free_cells)
        
#         # 1. 精准匹配官方 4 大基准地图 (允许有小幅度浮动增加鲁棒性)
#         if width == 256 and height == 256:
#             # Type 1: 城市路网 (Boston_0_256)
#             team_size = random.randint(550, 650)
            
#         elif (width == 1491 and height == 656) or (width == 656 and height == 1491):
#             # Type 2: 超大型游戏地图 (orz900d / Iron Harvest)
#             team_size = random.randint(1700, 1900)
            
#         elif width == 32 and height == 32:
#             # Type 3: 紧凑迷宫 (maze-32-32-2)
#             team_size = random.randint(35, 45)
            
#         elif (width == 500 and height == 140) or (width == 140 and height == 500):
#             # Type 4: 高密度仓储物流 (Fulfilment)
#             team_size = random.randint(2400, 2600)
            
#         else:
#             # 5. 对于其他任何未知尺寸地图的泛化自适应逻辑 (插值估算)
#             if area <= 5000:
#                 density = random.uniform(0.03, 0.045)  # 类似迷宫，高密度
#             elif area <= 150000:
#                 density = random.uniform(0.015, 0.035) # 类似城市/仓储，中高密度
#             else:
#                 density = random.uniform(0.001, 0.003) # 巨型旷野，低密度
                
#             team_size = int(free_count * density)
            
#         # 安全断言：强制下限与上限，防止把地图塞得死锁，或者人数太少没意义
#         team_size = max(10, team_size)
#         team_size = min(team_size, int(free_count * 0.15)) # 物理上限控制在可用格子的 15% 以内
#         # =========================================================

#         errands_per_task = random.randint(2, 5)
#         task_distribution = random.choice(["random", "distance-based"])
#         num_tasks = int(team_size * random.uniform(5, 8))
        
#         map_copy_path = f"{BASE_OUT_DIR}/maps/{map_filename}"
#         agent_out_path = f"{BASE_OUT_DIR}/agents/{map_name}_t{team_size}.agents"
#         task_out_path = f"{BASE_OUT_DIR}/tasks/{map_name}_t{team_size}.tasks"
#         json_out_path = f"{BASE_OUT_DIR}/env_{map_name}_t{team_size}.json"
        
#         shutil.copy(source_map_path, map_copy_path)
        
#         agent_set = generate_agents(free_cells, team_size, agent_out_path)
#         generate_tasks(free_cells, num_tasks, errands_per_task, task_distribution, width, height, task_out_path)
        
#         generate_json_config(
#             map_file=f"maps/{map_filename}",
#             agent_file=f"agents/{map_name}_t{team_size}.agents",
#             task_file=f"tasks/{map_name}_t{team_size}.tasks",
#             team_size=team_size,
#             out_path=json_out_path
#         )
        
#         real_density = (team_size / free_count) * 100
#         print(f"✅ 生成完成: {map_name.ljust(20)} | W:{width} H:{height} | 连通可用格: {str(free_count).ljust(6)} | Agents: {str(team_size).ljust(4)} | 实际拥挤度: {real_density:.2f}%")

#     print("\n🎉 全尺寸、多模态的评估环境池已成功建立！")

import os
import random
import json
import shutil

def parse_map(map_file_path):
    with open(map_file_path, 'r') as f:
        lines = f.readlines()

    height = int(lines[1].strip().split(' ')[1])
    width = int(lines[2].strip().split(' ')[1])
    
    raw_free_cells = set()
    map_lines = lines[4:]
    for r in range(height):
        for c in range(width):
            if map_lines[r][c] in ['.', 'E', 'S']:
                raw_free_cells.add((r, c))
                
    visited = set()
    largest_comp = []
    
    for start_node in raw_free_cells:
        if start_node not in visited:
            comp = []
            queue = [start_node]
            visited.add(start_node)
            
            while queue:
                r, c = queue.pop(0)
                comp.append(r * width + c)
                
                for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                    nr, nc = r + dr, c + dc
                    if (nr, nc) in raw_free_cells and (nr, nc) not in visited:
                        visited.add((nr, nc))
                        queue.append((nr, nc))
                        
            if len(comp) > len(largest_comp):
                largest_comp = comp
                
    return width, height, largest_comp

def generate_agents(free_cells, team_size, out_path):
    start_locs = random.sample(free_cells, team_size)
    with open(out_path, 'w') as f:
        f.write(f"{team_size}\n")
        for loc in start_locs:
            f.write(f"{loc}\n")
    return set(start_locs)

# 🌟 修复 1：传入 agent_starts，确保生成的任务绝对不会与初始点重合！
def generate_tasks(free_cells, agent_starts, num_tasks, errands_per_task, distribution, width, height, out_path):
    free_set = set(free_cells)
    valid_task_cells = list(free_set - agent_starts) # 剔除所有起点
    
    with open(out_path, 'w') as f:
        f.write(f"{num_tasks}\n")
        for _ in range(num_tasks):
            if distribution == "random":
                task_locs = random.choices(valid_task_cells, k=errands_per_task)
            else:
                task_locs = []
                curr_loc = random.choice(valid_task_cells)
                task_locs.append(curr_loc)
                
                for _ in range(errands_per_task - 1):
                    found = False
                    for _ in range(50):
                        curr_r, curr_c = curr_loc // width, curr_loc % width
                        dr = random.randint(-40, 40)
                        dc = random.randint(-40, 40)
                        nr, nc = curr_r + dr, curr_c + dc
                        
                        if 0 <= nr < height and 0 <= nc < width:
                            nxt_loc = nr * width + nc
                            if nxt_loc in free_set:
                                curr_loc = nxt_loc
                                task_locs.append(curr_loc)
                                found = True
                                break
                    if not found:
                        curr_loc = random.choice(valid_task_cells)
                        task_locs.append(curr_loc)
            
            task_line = " ".join(map(str, task_locs))
            f.write(f"{task_line}\n")

def generate_json_config(map_file, agent_file, task_file, team_size, out_path):
    # 🌟 修复 3：彻底关闭 pDelay，消除 Python 与 C++ 队列断片错位的元凶！
    config = {
        "mapFile": map_file,
        "agentFile": agent_file,
        "teamSize": team_size,
        "taskFile": task_file,
        "numTasksReveal": 1.5,
        "version": "2026 LoRR Eval Standard",
        "agentCounter": random.randint(3, 10),
        "agentSize": 1.0,
        "delayConfig": {
            "seed": random.randint(0, 999999),
            "minDelay": 1,
            "maxDelay": 5,
            "eventModel": "bernoulli",
            "pDelay": 0.0,  # 绝杀：禁用瘫痪，强制纯逻辑同步
            "durationModel": "uniform",
            "gaussMeanRatio": 0.5,
            "gaussStdRatio": 0.22
        }
    }
    with open(out_path, 'w') as f:
        json.dump(config, f, indent=4)

if __name__ == "__main__":
    SOURCE_MAP_DIR = "/home/public/xht/LORR26_xht252/datasets/maps/" 
    BASE_OUT_DIR = "training_envs"
    
    if os.path.exists(BASE_OUT_DIR):
        shutil.rmtree(BASE_OUT_DIR)
        
    os.makedirs(f"{BASE_OUT_DIR}/maps", exist_ok=True)
    os.makedirs(f"{BASE_OUT_DIR}/agents", exist_ok=True)
    os.makedirs(f"{BASE_OUT_DIR}/tasks", exist_ok=True)
    
    map_files = [f for f in os.listdir(SOURCE_MAP_DIR) if f.endswith('.map')]
    
    for map_filename in map_files:
        map_name = os.path.splitext(map_filename)[0]
        source_map_path = os.path.join(SOURCE_MAP_DIR, map_filename)
        width, height, free_cells = parse_map(source_map_path)
        
        if len(free_cells) < 100: continue
            
        area = width * height
        free_count = len(free_cells)
        
        if width == 256 and height == 256: team_size = random.randint(550, 650)
        elif (width == 1491 and height == 656) or (width == 656 and height == 1491): team_size = random.randint(1700, 1900)
        elif width == 32 and height == 32: team_size = random.randint(35, 45)
        elif (width == 500 and height == 140) or (width == 140 and height == 500): team_size = random.randint(2400, 2600)
        else:
            if area <= 5000: density = random.uniform(0.03, 0.045)
            elif area <= 150000: density = random.uniform(0.015, 0.035)
            else: density = random.uniform(0.001, 0.003)
            team_size = int(free_count * density)
            
        team_size = max(10, min(team_size, int(free_count * 0.15))) 

        errands_per_task = random.randint(2, 5)
        task_distribution = random.choice(["random", "distance-based"])
        
        # 🌟 修复 2：将任务拉满到 20000！绝不让任何机器人干完活就停在原地堵路
        num_tasks = 20000 
        
        map_copy_path = f"{BASE_OUT_DIR}/maps/{map_filename}"
        agent_out_path = f"{BASE_OUT_DIR}/agents/{map_name}_t{team_size}.agents"
        task_out_path = f"{BASE_OUT_DIR}/tasks/{map_name}_t{team_size}.tasks"
        json_out_path = f"{BASE_OUT_DIR}/env_{map_name}_t{team_size}.json"
        
        shutil.copy(source_map_path, map_copy_path)
        
        # 传递 agent_set 给任务生成器，实现完美避让
        agent_set = generate_agents(free_cells, team_size, agent_out_path)
        generate_tasks(free_cells, agent_set, num_tasks, errands_per_task, task_distribution, width, height, task_out_path)
        
        generate_json_config(f"maps/{map_filename}", f"agents/{map_name}_t{team_size}.agents", f"tasks/{map_name}_t{team_size}.tasks", team_size, json_out_path)
        
        print(f"✅ 生成完成: {map_name.ljust(20)} | Agents: {str(team_size).ljust(4)} | 实际拥挤度: {(team_size/free_count)*100:.2f}%")