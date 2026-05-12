import argparse
import logging
import sys
import time
import re


from maze import Action, Maze
from score import ScoreboardServer, ScoreboardFake
from hm10_esp32 import HM10ESP32Bridge

EXPECTED_NAME = "sixcar"

logging.basicConfig(
    format="%(asctime)s - %(name)s - %(levelname)s - %(message)s", level=logging.INFO
)
log = logging.getLogger(__name__)

TEAM_NAME = "carcarcarcar"
SERVER_URL = "http://carcar.ntuee.org/scoreboard"
MAZE_FILE = "data/big_maze_114.csv"
# MAZE_FILE = "data/medium_maze.csv"
BT_PORT = "COM14"


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", help="0: treasure-hunting, 1: self-testing", type=str)
    parser.add_argument("--maze-file", default=MAZE_FILE, help="Maze file", type=str)
    parser.add_argument("--bt-port", default=BT_PORT, help="Bluetooth port", type=str)
    parser.add_argument("--team-name", default=TEAM_NAME, help="Your team name", type=str)
    parser.add_argument("--server-url", default=SERVER_URL, help="Server URL", type=str)
    parser.add_argument("--time-constrain", default=70, type=float, help="Time budget in seconds")
    return parser.parse_args()


def setup_bridge(port: str, expected_name: str):
    bridge = HM10ESP32Bridge(port=port)

    current_name = bridge.get_hm10_name()
    if current_name != expected_name:
        print(f"Target mismatch. Current: {current_name}, Expected: {expected_name}")
        print(f"Updating target name to {expected_name}...")

        if bridge.set_hm10_name(expected_name):
            print("✅ Name updated successfully. Resetting ESP32...")
            bridge.reset()
            bridge = HM10ESP32Bridge(port=port)
        else:
            print("❌ Failed to set name. Exiting.")
            sys.exit(1)

    status = bridge.get_status()
    if status != "CONNECTED":
        print(f"⚠️ ESP32 is {status}. Please ensure HM-10 is advertising. Exiting.")
        sys.exit(0)

    print(f"✨ Ready! Connected to {expected_name}")
    return bridge


def wait_msg(bridge, timeout=None):
    """
    Blocking wait for one message from Arduino.
    timeout=None -> wait forever
    return: str or None (if timeout)
    """
    t0 = time.time()
    while True:
        msg = bridge.listen()
        if msg:
            msg = msg.strip()
            print(f"[HM10]: {msg}")
            return msg

        if timeout is not None and (time.time() - t0) > timeout:
            return None

        time.sleep(0.05)

UID_PATTERN = re.compile(r"^[0-9A-Fa-f]{8,32}$")  # 依你實際 UID 長度可再收斂

def normalize_uid(raw: str):
    """
    清理/驗證 UID
    return: 正規化後 UID(大寫) 或 None
    """
    if raw is None:
        return None

    uid = raw.strip().replace(" ", "").replace("-", "")
    uid = uid.upper()

    # 可依硬體實際格式調整：
    # 例如固定 8 或 14 或 16 bytes(十六進位長度 16/28/32...)
    if not UID_PATTERN.fullmatch(uid):
        return None

    return uid

def main(mode: str, bt_port: str, team_name: str, server_url: str, maze_file: str, time_constrain: float):
    maze = Maze(maze_file)
    
    # point = ScoreboardFake(team_name, "data/fakeUID.csv")
    # main_road = maze.find_main_road()
    # print(main_road)
    # node_dict = maze.get_node_dict()
    # path = maze.strategy(node_dict[25])
    # actions = maze.getActions(path)
    # cmds = maze.actions_to_str(actions)
    # print(cmds)
    # deadend_info = maze.compute_deadend_scores_with_coords(start_idx=25)
    # print(deadend_info)

    bridge = None
    if mode in ["0", "1"]:
        bridge = setup_bridge(port=bt_port, expected_name=EXPECTED_NAME)

    if mode == "0":
        si = 25
        log.info("Mode 0: Treasure-hunting (time-constrained optimizer)")

        # node_dict = maze.get_node_dict()
        # if 25 not in node_dict:
        #     log.error("Node 25 not found in maze.")
        #     sys.exit(1)

        # 1) 先算 deadend 分數
        maze.compute_deadend_scores_with_coords(start_idx=si)

        # 2) 用新演算法規劃
        ans = maze.best_score_route_under_time(
            time_constrain=time_constrain,
            start_idx=si
        )

        log.info(f"Best score = {ans['best_score']}")
        log.info(f"Used time  = {ans['used_time']} s")
        log.info(f"Visited deadends = {ans['visited_deadends']}")
        log.info(f"Route nodes = {ans['route_nodes']}")
        log.info(f"Route actions(raw) = {ans['route_actions']}")

        cmds = ans["route_actions"]

        # 3) 忽略最前面的 f（你指定要拿掉）
        if cmds.startswith("f"):
            cmds = cmds[1:]
            log.info("Dropped first 'f' from planned commands.")
        else:
            log.warning(f"First cmd is not 'f': {cmds[:1]}")

        # 4) 尾端保險：多個 b + h（避免漏讀最後 UID 或停車誤差）
        # 你可以依車況調整 b 的數量
        safety_tail = "bbbbh"
        cmds = cmds + safety_tail
        log.info(f"Final commands(with safety tail) = {cmds}")

        if len(cmds) == 0:
            log.error("No command to send.")
            sys.exit(1)
        
        
        point = ScoreboardServer(team_name, server_url)
        bridge.send("s")
        time.sleep(0.01)
        
        # 5) preload 前 3 個
        preload = min(3, len(cmds))
        for i in range(preload):
            bridge.send(cmds[i])
            log.info(f"preload sent: {cmds[i]}")

        # 6) 事件驅動送命令
        next_idx = preload
        while next_idx < len(cmds):
            msg = wait_msg(bridge, timeout=None)
            if not msg:
                continue

            if msg == "n" or msg.endswith("n"):
                bridge.send(cmds[next_idx])
                log.info(f"sent: {cmds[next_idx]}")
                next_idx += 1

            if msg.startswith("i"):
                raw_uid = msg[1:9]  # 可能是空字串
                uid = normalize_uid(raw_uid)

                if uid is None:
                    log.warning(f"[UID] Invalid UID format, dropped. raw={raw_uid!r}, msg={msg!r}")
                    continue

                try:
                    log.info(f"[UID] read uid: {uid}")
                    point.add_UID(uid)
                except Exception as e:
                    # 防止因為錯誤 UID / 重複 UID / server 異常而中止主程式
                    log.exception(f"[UID] add_UID failed, dropped uid={uid}, err={e}")
                    continue


        log.info("arrive")


    elif mode == "1":
        log.info("Mode 1: Self-testing mode.")
        bridge.send("f")
        bridge.send("f")
        bridge.send("f")
        log.info("Sent f,f,f. Waiting for events... (Ctrl+C to stop)")

        try:
            while True:
                msg = bridge.listen()
                if msg == "n":
                    bridge.send("l")
                    log.info("sent 'l'")
        except KeyboardInterrupt:
            log.info("Stopped by user.")

    
    elif mode == "2":
        log.info("Mode 2: Time-constrained scoring route test")

        # 1) 算 deadend 分數（你現在預設 start_idx=25）
        score_info = maze.compute_deadend_scores_with_coords(start_idx=25)
        log.info(f"Deadend score count: {len(score_info)}")

        # 2) 求時間限制下最佳路徑
        ans = maze.best_score_route_under_time(
            time_constrain=time_constrain,
            start_idx=25
        )

        log.info(f"Best score = {ans['best_score']}")
        log.info(f"Used time  = {ans['used_time']} s")
        log.info(f"Visited deadends = {ans['visited_deadends']}")
        log.info(f"Route nodes = {ans['route_nodes']}")
        log.info(f"Route actions = {ans['route_actions']}")

        # 如果你想在終端直接看
        print("==== RESULT ====")
        print("best_score:", ans["best_score"])
        print("used_time :", ans["used_time"])
        print("deadends  :", ans["visited_deadends"])
        print("nodes     :", ans["route_nodes"])
        print("actions   :", ans["route_actions"])

    else:
        log.error("Invalid mode")
        sys.exit(1)

if __name__ == "__main__":
    args = parse_args()
    main(**vars(args))
