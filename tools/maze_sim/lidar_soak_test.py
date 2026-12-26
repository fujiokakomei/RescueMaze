"""T-mini Plus の連続動作テスト。
使い方: python lidar_soak_test.py [分] [COMポート]   例: python lidar_soak_test.py 30 COM11
EaiLidarTest のテストは止めてから実行する(ポートは同時に使えない)。
"""
import csv, ctypes, json, sys, time
import serial

minutes = float(sys.argv[1]) if len(sys.argv) > 1 else 30
port = sys.argv[2] if len(sys.argv) > 2 else "COM11"
tag = time.strftime("%Y%m%d_%H%M%S")
INTERVAL = 10   # 集計間隔(秒)
GAP = 0.5       # これ以上データが来なければ「途切れ」とみなす(秒)
START_LIMIT = 5 # 開始からデータが来るまでの許容時間(秒)

# 計測中だけスリープと画面オフを抑止する(プロセス終了で自動的に元へ戻る)
ctypes.windll.kernel32.SetThreadExecutionState(0x80000000 | 0x1 | 0x2)

buf = bytearray()
tot = dict(bytes=0, ok=0, bad=0, junk=0, rot=0, points=0, valid=0)
events, rot_points, freqs = [], [], []
cur_points = 0
synced = False


def parse():
    """buf から完全なパケットを取り出す(3バイト/点、強度8bit)。"""
    global cur_points, synced
    i, n = 0, len(buf)
    while n - i >= 10:
        if buf[i] != 0xAA or buf[i + 1] != 0x55:
            i += 1
            tot["junk"] += synced
            continue
        cnt = buf[i + 3]
        size = 10 + 3 * cnt
        if n - i < size:
            break
        p = buf[i:i + size]
        x = 0x55AA
        for o in (2, 4, 6):
            x ^= p[o] | p[o + 1] << 8
        valid = 0
        for o in range(10, size, 3):
            v = p[o + 1] | p[o + 2] << 8
            x ^= p[o] ^ v
            valid += (v & 0xFFFC) != 0
        if x != (p[8] | p[9] << 8):
            tot["bad"] += 1
            events.append((time.strftime("%H:%M:%S"), "checksum error"))
            i += 2
            continue
        synced = True
        tot["ok"] += 1
        if p[2] & 1:                      # 1周の開始パケット
            tot["rot"] += 1
            if p[2] >> 1:
                if time.monotonic() - t0 > 5:
                    freqs.append((p[2] >> 1) / 10)
            if tot["rot"] > 1:
                # 回転が安定するまでの最初の5秒は除く
                if time.monotonic() - t0 > 5:
                    rot_points.append(cur_points)
                    if cur_points < 600:
                        events.append((time.strftime("%H:%M:%S"), f"short rotation {cur_points} pts"))
            cur_points = 0
        else:
            cur_points += cnt
            tot["points"] += cnt
            tot["valid"] += valid
        i += size
    del buf[:i]


def query(s, cmd, size):
    s.reset_input_buffer()
    s.write(bytes((0xA5, cmd)))
    return s.read(size)


s = serial.Serial(port, 230400, timeout=0.5)
s.set_buffer_size(rx_size=262144)
s.dtr = False
rows, max_gap, first_data, error = [], 0.0, None, None
t0 = last = time.monotonic()
wall0 = time.time()
try:
    s.timeout = 0.05
    s.write(b"\xA5\x60")
    nxt, prev = t0 + INTERVAL, dict(tot)
    while time.monotonic() - t0 < minutes * 60:
        data = s.read(s.in_waiting or 1)
        now = time.monotonic()
        if data:
            if first_data is None:
                first_data = now - t0
            else:
                gap = now - last
                max_gap = max(max_gap, gap)
                if gap >= GAP:
                    events.append((time.strftime("%H:%M:%S"), f"data gap {gap:.2f}s"))
            last = now
            tot["bytes"] += len(data)
            buf += data
            parse()
        elif first_data is None and now - t0 > START_LIMIT:
            raise RuntimeError("開始後にデータが来ない")
        elif now - last > 10:
            raise RuntimeError("10秒以上データが途絶えた")
        if now >= nxt:
            d = {k: tot[k] - prev[k] for k in tot}
            rows.append(dict(elapsed_s=round(now - t0), rot_hz=round(d["rot"] / INTERVAL, 2),
                             kpts=round(d["points"] / INTERVAL / 1000, 3),
                             valid_pct=round(100 * d["valid"] / max(d["points"], 1), 1),
                             bad=d["bad"], junk=d["junk"], events=len(events)))
            prev = dict(tot)
            nxt += INTERVAL
            if len(rows) % 6 == 0:
                print(rows[-1], flush=True)
except Exception as e:
    error = f"{type(e).__name__}: {e}"
finally:
    elapsed = time.monotonic() - t0
    wall = time.time() - wall0
    try:
        s.write(b"\xA5\x65")
        time.sleep(1)
        s.timeout = 1
        health = query(s, 0x91, 10).hex(" ")
        s.write(b"\xA5\x65")
        s.close()
    except Exception as e:
        health = f"error {e}"

rp = sorted(rot_points)
summary = dict(
    error=error, elapsed_s=round(elapsed, 1), wall_minus_mono_s=round(wall - elapsed, 1),
    first_data_s=first_data and round(first_data, 2), **tot, max_gap_s=round(max_gap, 3),
    avg_hz=round(tot["rot"] / max(elapsed - (first_data or 0), 1), 3),
    reported_hz=[min(freqs), max(freqs)] if freqs else None,
    points_per_rot=dict(min=rp[0], p1=rp[len(rp) // 100], median=rp[len(rp) // 2], max=rp[-1]) if rp else None,
    rot_below_90pct_median=sum(v < 0.9 * rp[len(rp) // 2] for v in rp) if rp else None,
    health_after=health, events=events[:50], event_count=len(events))
print(json.dumps(summary, ensure_ascii=False, indent=1))
with open(f"soak_{tag}.json", "w", encoding="utf-8") as f:
    json.dump(summary, f, ensure_ascii=False, indent=1)
if rows:
    with open(f"soak_{tag}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows(rows)
