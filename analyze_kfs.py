#!/usr/bin/env python3
"""
KFS 布局分析工具 — 帮 R1 决定拿哪两个 R1 KFS 使 R2 路径最短
========================================================
用法:
    python3 analyze_kfs.py

输入格式（对手摆放的布局，用 0=空 1=R1 2=R2 3=假 填充 4×3 网格）:
    row1: 1 0 2
    row2: 0 2 1
    row3: 0 3 2
    row4: 2 1 0

也可以从命令行直接传入:
    python3 analyze_kfs.py "1,0,2; 0,2,1; 0,3,2; 2,1,0"
"""

import sys
from kfs_planner import KFSPlanner


def parse_blocks(input_str: str = None) -> dict:
    """解析 KFS 布局，返回 {(row,col): type}。"""
    if input_str is None:
        print("输入 4×3 KFS 布局 (0=空 1=R1 2=R2 3=假):")
        print("  格式: row1: a b c")
        print("  示例: row1: 1 0 2")
        rows = []
        for i in range(4):
            while True:
                line = input(f"  row{i+1}: ").strip()
                parts = line.replace(",", " ").replace(";", " ").split()
                if len(parts) == 3:
                    rows.append([int(x) for x in parts])
                    break
                print("  需要 3 个数字，用空格或逗号分隔")
    else:
        rows = []
        for part in input_str.replace(";", "\n").split("\n"):
            nums = [int(x) for x in part.replace(",", " ").split() if x.strip()]
            if len(nums) == 3:
                rows.append(nums)
        if len(rows) != 4:
            print(f"错误: 需要 4 行，收到 {len(rows)} 行")
            sys.exit(1)

    blocks = {}
    for r in range(4):
        for c in range(3):
            v = rows[r][c]
            if v != 0:
                blocks[(r + 1, c + 1)] = v
    return blocks


def analyze(blocks: dict):
    """分析所有 R1 拿取方案，推荐最优。"""
    # 找出所有 R1 位置
    r1_positions = [(r, c) for (r, c), v in blocks.items() if v == 1]
    if len(r1_positions) != 3:
        print(f"⚠ 预期 3 个 R1 KFS，实际有 {len(r1_positions)} 个")
        if len(r1_positions) < 1:
            print("  没有 R1？无需分析。")
            return

    print()
    print("=" * 60)
    print("  KFS 布局分析 — R1 最优拿取策略")
    print("=" * 60)

    # 打印布局
    labels = {1: "R1", 2: "R2", 3: "假", -1: "空"}
    print("\n对手布局:")
    for r in (4, 3, 2, 1):
        cells = []
        for c in (1, 2, 3):
            v = blocks.get((r, c), -1)
            cells.append(labels.get(v, "?"))
        print(f"  row{r}:  {'  '.join(cells)}")

    results = []
    for skip_idx in range(len(r1_positions)):
        # 构建"留第 skip_idx 个 R1"的布局
        test_blocks = {}
        for i, pos in enumerate(r1_positions):
            test_blocks[pos] = 1 if i == skip_idx else -1  # skip_idx=留, 其他=拿走变空
        for pos, v in blocks.items():
            if v != 1:
                test_blocks[pos] = v

        planner = KFSPlanner()
        planner.set_blocks(test_blocks)
        actions = planner.plan_collect_2_r2()

        left_pos = r1_positions[skip_idx]
        taken = [r1_positions[i] for i in range(3) if i != skip_idx]

        if actions is None:
            print(f"\n  留({left_pos[0]},{left_pos[1]}): ❌ 无解!")
            results.append((float('inf'), left_pos, taken, None))
        else:
            # 计算预估时间（从 Dijkstra 代价）
            # 动作序列最后一个 state 的 dist 值就是总预估时间
            total_actions = len(actions)
            print(f"\n  留({left_pos[0]},{left_pos[1]}): ✓ 有解 "
                  f"({total_actions} 个动作)")
            results.append((total_actions, left_pos, taken, actions))

    # 排序: 动作数最少 = 最快
    results.sort(key=lambda x: x[0])

    print()
    print("=" * 60)
    print("  🏆 最优策略")
    print("=" * 60)

    if results[0][0] == float('inf'):
        print("  全死局！无法规划。")
        return

    best = results[0]
    print(f"  拿走: ({best[2][0][0]},{best[2][0][1]}) 和 ({best[2][1][0]},{best[2][1][1]})")
    print(f"  留:   ({best[1][0]},{best[1][1]})")
    print(f"  预估: {best[0]} 个动作")

    if len(results) > 1 and results[1][0] != float('inf'):
        second = results[1]
        print(f"\n  备选:")
        print(f"  拿走: ({second[2][0][0]},{second[2][0][1]}) 和 ({second[2][1][0]},{second[2][1][1]})")
        print(f"  留:   ({second[1][0]},{second[1][1]})")
        print(f"  预估: {second[0]} 个动作")

    if results[0][3]:
        print(f"\n  R2 动作序列:")
        for i, a in enumerate(results[0][3]):
            print(f"    {i+1}. [{a['type']:6s}] {a['desc']}")


if __name__ == "__main__":
    if len(sys.argv) > 1:
        # 命令行参数模式
        arg = " ".join(sys.argv[1:])
        blocks = parse_blocks(arg)
        analyze(blocks)
    else:
        # 交互模式
        print("╔══════════════════════════════════════════════════════╗")
        print("║     KFS 布局分析 — R1 最优拿取策略                     ║")
        print("║     输入对手摆放的 4×3 布局，输出最优 R1 选择           ║")
        print("╚══════════════════════════════════════════════════════╝")
        blocks = parse_blocks()
        analyze(blocks)
