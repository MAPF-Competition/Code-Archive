import json
import argparse
import os
import numpy as np

def analyze_lorr_log(json_path):
    if not os.path.exists(json_path):
        print(f"❌ 找不到日志文件: {json_path}")
        return

    with open(json_path, 'r') as f:
        try:
            data = json.load(f)
        except json.JSONDecodeError:
            print(f"❌ 解析 JSON 失败，文件可能损坏: {json_path}")
            return

    print("\n" + "="*50)
    print("🏆 LORR 性能评估报告 (Execution Track) 🏆")
    print("="*50)

    # ---------------------------------------------------------
    # 1. 基础全局指标 (Global Metrics)
    # ---------------------------------------------------------
    team_size = data.get("teamSize", 0)
    num_tasks_finished = data.get("numTaskFinished", 0)
    makespan = data.get("makespan", 0)
    sum_of_cost = data.get("sumOfCost", 0)
    
    throughput_rate = (num_tasks_finished / makespan * 1000) if makespan > 0 else 0

    print("【全局统计指标】")
    print(f"🤖 智能体数量 (Team Size)    : {team_size}")
    print(f"⏱️ 模拟总时长 (Makespan)     : {makespan} Ticks")
    print(f"✅ 总完成任务数 (Throughput) : {num_tasks_finished} 个")
    print(f"🔋 交通总成本 (Sum of Cost)  : {sum_of_cost}")
    print(f"🚀 标准化吞吐率              : {throughput_rate:.2f} 任务/千步")

    # ---------------------------------------------------------
    # 2. 任务生命周期与服务时间分析 (Service Time Analysis)
    # ---------------------------------------------------------
    events = data.get("events", [])
    service_times = []
    wait_times = []
    
    assigned_dict = {}
    revealed_dict = {}
    
    # 🌟 强力兼容解析器：应对官方 C++ 引擎的精简数组格式
    def extract_event_data(ev):
        if isinstance(ev, dict):
            return ev.get("task_id", ev.get("task")), ev.get("timestep", ev.get("time")), ev.get("type", ev.get("event_type", ""))
        elif isinstance(ev, list) and len(ev) >= 3:
            # 官方常见格式: [task_id, timestep, "event_name"]
            return ev[0], ev[1], str(ev[2])
        return None, None, None

    # 展平所有复杂的嵌套结构
    flat_events = []
    event_blocks = list(events.values()) if isinstance(events, dict) else events

    for block in event_blocks:
        if not block: continue
        # 如果 block 是一个列表的列表（单个 agent 的多条事件）
        if isinstance(block, list) and len(block) > 0 and isinstance(block[0], (list, dict)):
            for ev in block:
                tid, ts, etype = extract_event_data(ev)
                if tid is not None: flat_events.append((tid, ts, etype))
        # 如果 block 直接就是一个单条事件
        elif isinstance(block, (list, dict)):
            tid, ts, etype = extract_event_data(block)
            if tid is not None: flat_events.append((tid, ts, etype))

    # 分析事件时间差
    for task_id, t_step, e_type in flat_events:
        e_type = e_type.lower()
        if "revealed" in e_type:
            revealed_dict[task_id] = t_step
        elif "assigned" in e_type:
            assigned_dict[task_id] = t_step
        elif "finished" in e_type:
            if task_id in assigned_dict:
                service_times.append(t_step - assigned_dict[task_id])
            if task_id in revealed_dict and task_id in assigned_dict:
                wait_times.append(assigned_dict[task_id] - revealed_dict[task_id])

    print("\n【任务效率深度分析】")
    if service_times:
        print(f"🏃 平均服务时间 (Avg Service Time) : {np.mean(service_times):.2f} Ticks (越低越好)")
        print(f"   - 最快完成: {np.min(service_times)} Ticks | 最慢完成: {np.max(service_times)} Ticks")
    else:
        print("🏃 平均服务时间: 暂无数据")

    if wait_times:
        print(f"⏳ 平均等待时间 (Avg Wait Time)    : {np.mean(wait_times):.2f} Ticks")

    # ---------------------------------------------------------
    # 3. 错误与碰撞分析 (Safety & Errors)
    # ---------------------------------------------------------
    errors = data.get("errors", [])
    print("\n【安全与错误日志】")
    if not errors:
        print("🟢 无违规记录 (No physical collisions or invalid moves)")
    else:
        print(f"🔴 发现 {len(errors)} 个严重违规/错误！")
        for err in errors[:5]:
            print(f"   - {err}")
        if len(errors) > 5:
            print("   - ... (更多违规被省略)")
            
    print("="*50 + "\n")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Evaluate LORR Training/Execution Log")
    parser.add_argument("-f", "--file", type=str, default="output_train_log.json", help="Path to the JSON log file")
    args = parser.parse_args()
    analyze_lorr_log(args.file)