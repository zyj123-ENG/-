"""在四行离散地图上复核满匣续作与重复消息。只使用 Python 标准库。"""
import csv
import json
from math import dist
from pathlib import Path

OUT = Path(__file__).resolve().parent


def run():
    # 每个通道只配置一个待采冠层侧。若需作业两侧，分别建立任务。
    plan = []
    for row in range(1, 5):
        stations = (0, 6, 12, 18) if row % 2 else (18, 12, 6, 0)
        y = 3 * (row - 1)
        for a, b in zip(stations, stations[1:]):
            key = f"R{row}-N-{min(a,b):02d}"
            plan.append((key, (a, y), (b, y)))
    events, completed = [], set()
    pos = plan[0][1]

    def event(kind, end, key=""):
        nonlocal pos
        events.append([len(events) + 1, kind, key, *pos, *end, dist(pos, end)])
        pos = end

    def commit(key):
        if key in completed:
            event("忽略重复回执", pos, key)
            return
        completed.add(key)
        event("写入已完成", pos, key)

    for key, start, end in plan:
        if key in completed:
            continue
        if pos != start:
            event("地头连接", start)
        event("有效作业", end, key)
        commit(key)
        if key == "R2-N-12":
            # 满匣退回行口，持久化断点，交接后回到同一段端点。
            checkpoint = json.dumps(dict(completed=sorted(completed), next_xy=pos))
            event("换匣调位", (18, 3))
            event("交接确认", pos, "M01")
            saved = json.loads(checkpoint)
            completed = set(saved["completed"])
            commit(key)  # 模拟通信恢复后的重复完成回执
            event("换匣调位", tuple(saved["next_xy"]))
    length = lambda kind: sum(e[-1] for e in events if e[1] == kind)
    work = [e[2] for e in events if e[1] == "有效作业"]
    assert set(work) == completed == {p[0] for p in plan}
    assert len(work) == len(completed)
    result = dict(segments=len(plan), completed=len(completed),
                  duplicate_work=len(work)-len(set(work)),
                  work_m=length("有效作业"), transfer_m=length("换匣调位"),
                  headland_m=length("地头连接"), total_m=sum(e[-1] for e in events))
    with (OUT / "coverage_events.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(["序号","类型","任务","起点x_m","起点y_m","终点x_m","终点y_m","距离_m"])
        writer.writerows(events)
    (OUT / "coverage_summary.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(result)


if __name__ == "__main__":
    run()
