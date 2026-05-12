import logging
import math
from enum import IntEnum
from collections import deque

import pandas

from node import Direction, Node

log = logging.getLogger(__name__)


class Action(IntEnum):
    ADVANCE = 1
    U_TURN = 2
    TURN_RIGHT = 3
    TURN_LEFT = 4
    HALT = 5


class Maze:
    def __init__(self, filepath: str):
        self.raw_data = pandas.read_csv(filepath).values
        self.nodes = []
        self.node_dict = {}
        self.deadends = []
        self.initial_dir = Direction.SOUTH

        row, _ = self.raw_data.shape
        for i in range(row):
            node_index = int(self.raw_data[i][0])
            node = Node(node_index)
            self.nodes.append(node)
            self.node_dict[node_index] = node

        for i in range(row):
            current_node = self.nodes[i]
            for j in range(1, 5):
                if j < len(self.raw_data[i]) and not math.isnan(self.raw_data[i][j]):
                    successor_idx = int(self.raw_data[i][j])
                    if successor_idx in self.node_dict:
                        current_node.set_successor(self.node_dict[successor_idx], j)

        self.find_deadends()

    def find_deadends(self):
        self.deadends = []
        for _, maze_node in self.node_dict.items():
            if len(maze_node.get_successors()) == 1:
                self.deadends.append(maze_node)
        log.info(f"Found {len(self.deadends)} deadends in the maze")
        return self.deadends

    def get_node_dict(self):
        return self.node_dict

    def getAction(self, car_dir, node_from: Node, node_to: Node):
        if not node_from.is_successor(node_to):
            log.error(
                f"Error: Node {node_to.get_index()} is not a successor of Node {node_from.get_index()}"
            )
            return 0, car_dir

        next_dir = node_from.get_direction(node_to)

        if car_dir == Direction.NORTH:
            if next_dir == Direction.NORTH:
                return Action.ADVANCE, next_dir
            elif next_dir == Direction.WEST:
                return Action.TURN_LEFT, next_dir
            elif next_dir == Direction.EAST:
                return Action.TURN_RIGHT, next_dir
            elif next_dir == Direction.SOUTH:
                return Action.U_TURN, next_dir

        elif car_dir == Direction.SOUTH:
            if next_dir == Direction.SOUTH:
                return Action.ADVANCE, next_dir
            elif next_dir == Direction.WEST:
                return Action.TURN_RIGHT, next_dir
            elif next_dir == Direction.EAST:
                return Action.TURN_LEFT, next_dir
            elif next_dir == Direction.NORTH:
                return Action.U_TURN, next_dir

        elif car_dir == Direction.WEST:
            if next_dir == Direction.WEST:
                return Action.ADVANCE, next_dir
            elif next_dir == Direction.SOUTH:
                return Action.TURN_LEFT, next_dir
            elif next_dir == Direction.NORTH:
                return Action.TURN_RIGHT, next_dir
            elif next_dir == Direction.EAST:
                return Action.U_TURN, next_dir

        elif car_dir == Direction.EAST:
            if next_dir == Direction.EAST:
                return Action.ADVANCE, next_dir
            elif next_dir == Direction.SOUTH:
                return Action.TURN_RIGHT, next_dir
            elif next_dir == Direction.NORTH:
                return Action.TURN_LEFT, next_dir
            elif next_dir == Direction.WEST:
                return Action.U_TURN, next_dir

        return 0, car_dir

    def compute_deadend_scores_with_coords(self, start_idx=25):
        if start_idx not in self.node_dict:
            log.error(f"start_idx {start_idx} not found.")
            self.node_coords = {}
            self.deadend_scores = {}
            return {}

        delta = {
            Direction.NORTH: (0, 1),
            Direction.SOUTH: (0, -1),
            Direction.WEST: (-1, 0),
            Direction.EAST: (1, 0),
        }

        coords = {}
        q = deque([start_idx])
        coords[start_idx] = (0, 0)

        while q:
            u_idx = q.popleft()
            ux, uy = coords[u_idx]
            u_node = self.node_dict[u_idx]

            for v_node, d, _ in u_node.get_successors():
                v_idx = v_node.get_index()
                dx, dy = delta[d]
                cand = (ux + dx, uy + dy)

                if v_idx not in coords:
                    coords[v_idx] = cand
                    q.append(v_idx)
                elif coords[v_idx] != cand:
                    log.warning(
                        f"Coordinate conflict at node {v_idx}: existing={coords[v_idx]}, new={cand}"
                    )

        for idx in self.node_dict.keys():
            if idx not in coords:
                coords[idx] = (10**6, 10**6)
                log.warning(f"Node {idx} is disconnected from start {start_idx}.")

        sx, sy = coords[start_idx]
        scores = {}
        result = {}

        for dn in self.deadends:
            di = dn.get_index()
            x, y = coords[di]
            score = (abs(x - sx) + abs(y - sy)) * 30
            scores[di] = score
            result[di] = {"coord": (x, y), "score": score}

        self.node_coords = coords
        self.deadend_scores = scores

        sorted_items = sorted(result.items(), key=lambda kv: kv[1]["score"])
        log.info(f"Deadend scores (sorted): {sorted_items}")

        return result

    def best_score_route_under_time(self, time_constrain=65.0, start_idx=25):
        import heapq

        if start_idx not in self.node_dict:
            log.error(f"start_idx {start_idx} not found.")
            return {
                "best_score": 0,
                "used_time": 0.0,
                "route_nodes": [start_idx],
                "route_actions": "",
                "visited_deadends": [],
            }

        if not hasattr(self, "deadend_scores") or not self.deadend_scores:
            self.compute_deadend_scores_with_coords(start_idx=start_idx)

        dead_idxs = [n.get_index() for n in self.deadends]
        n = len(dead_idxs)
        if n == 0:
            return {
                "best_score": 0,
                "used_time": 0.0,
                "route_nodes": [start_idx],
                "route_actions": "",
                "visited_deadends": [],
            }

        action_cost = {
            Action.ADVANCE: 0.85,
            Action.TURN_LEFT: 1.25,
            Action.TURN_RIGHT: 1.25,
            Action.U_TURN: 1.95,
        }

        headings = [Direction.NORTH, Direction.SOUTH, Direction.WEST, Direction.EAST]
        h2i = {h: i for i, h in enumerate(headings)}

        def shortest_time_path_multi_end_heading(s_idx, e_idx, s_heading):
            dist = {}
            parent = {}
            pq = []

            st = (s_idx, s_heading)
            dist[st] = 0.0
            heapq.heappush(pq, (0.0, s_idx, s_heading))

            while pq:
                cur_t, u, h = heapq.heappop(pq)
                if cur_t != dist.get((u, h), float("inf")):
                    continue

                u_node = self.node_dict[u]
                for v_node, _, _ in u_node.get_successors():
                    v = v_node.get_index()
                    act, nh = self.getAction(h, u_node, v_node)
                    if act == 0:
                        continue

                    nt = cur_t + action_cost[act]
                    st2 = (v, nh)
                    if nt < dist.get(st2, float("inf")):
                        dist[st2] = nt
                        parent[st2] = (u, h, act)
                        heapq.heappush(pq, (nt, v, nh))

            results = {}
            for eh in headings:
                goal = (e_idx, eh)
                if goal not in dist:
                    continue

                nodes_rev = []
                acts_rev = []
                cur = goal
                while cur != st:
                    nodes_rev.append(cur[0])
                    pu, ph, act = parent[cur]
                    acts_rev.append(act)
                    cur = (pu, ph)

                nodes_rev.append(s_idx)
                nodes = list(reversed(nodes_rev))
                acts = list(reversed(acts_rev))
                results[eh] = (dist[goal], nodes, acts)

            return results

        start_trans = [dict() for _ in range(n)]
        for i, di in enumerate(dead_idxs):
            start_trans[i] = shortest_time_path_multi_end_heading(
                start_idx, di, self.initial_dir
            )

        trans = [[[dict() for _ in range(n)] for _ in headings] for _ in range(n)]
        for i, di in enumerate(dead_idxs):
            for h_idx, h in enumerate(headings):
                for j, dj in enumerate(dead_idxs):
                    if i != j:
                        trans[i][h_idx][j] = shortest_time_path_multi_end_heading(di, dj, h)

        dead_scores = [self.deadend_scores.get(d, 0) for d in dead_idxs]
        score_mask = [0] * (1 << n)
        for m in range(1 << n):
            s = 0
            for i in range(n):
                if (m >> i) & 1:
                    s += dead_scores[i]
            score_mask[m] = s

        INF = 1e18
        dp = [[[[INF] * 2 for _ in headings] for _ in range(n)] for _ in range(1 << n)]
        parent = {}

        def segment_cost_with_first_f_discount(actions, used_first_f_flag):
            c = 0.0
            for a in actions:
                c += action_cost[a]
            if used_first_f_flag == 0 and len(actions) > 0 and actions[0] == Action.ADVANCE:
                return c - 1.0, 1
            return c, used_first_f_flag

        for i in range(n):
            for eh, (_, seg_nodes, seg_actions) in start_trans[i].items():
                h_idx = h2i[eh]
                seg_t, new_ff = segment_cost_with_first_f_discount(seg_actions, 0)
                if seg_t <= time_constrain:
                    m = 1 << i
                    if seg_t < dp[m][i][h_idx][new_ff]:
                        dp[m][i][h_idx][new_ff] = seg_t
                        parent[(m, i, h_idx, new_ff)] = (0, -1, -1, 0, seg_nodes, seg_actions)

        for m in range(1 << n):
            for i in range(n):
                for h_idx in range(len(headings)):
                    for ff in (0, 1):
                        cur_t = dp[m][i][h_idx][ff]
                        if cur_t >= INF or cur_t > time_constrain:
                            continue

                        for j in range(n):
                            if (m >> j) & 1:
                                continue
                            res_dict = trans[i][h_idx][j]
                            if not res_dict:
                                continue

                            for eh, (_, seg_nodes, seg_actions) in res_dict.items():
                                nh_idx = h2i[eh]
                                seg_t, nff = segment_cost_with_first_f_discount(seg_actions, ff)
                                nt = cur_t + seg_t
                                nm = m | (1 << j)

                                if nt <= time_constrain and nt < dp[nm][j][nh_idx][nff]:
                                    dp[nm][j][nh_idx][nff] = nt
                                    parent[(nm, j, nh_idx, nff)] = (
                                        m, i, h_idx, ff, seg_nodes, seg_actions
                                    )

        best = None
        for m in range(1 << n):
            sc = score_mask[m]
            for i in range(n):
                for h_idx in range(len(headings)):
                    for ff in (0, 1):
                        t = dp[m][i][h_idx][ff]
                        if t >= INF or t > time_constrain:
                            continue
                        cand = (sc, -t, (m, i, h_idx, ff))
                        if best is None or cand > best:
                            best = cand

        if best is None:
            return {
                "best_score": 0,
                "used_time": 0.0,
                "route_nodes": [start_idx],
                "route_actions": "",
                "visited_deadends": [],
            }

        best_score = best[0]
        state = best[2]

        segments = []
        visited_set_mask = state[0]
        cur = state
        while True:
            if cur not in parent:
                break
            pm, pi, ph, pff, seg_nodes, seg_actions = parent[cur]
            segments.append((seg_nodes, seg_actions))
            if pm == 0 and pi == -1:
                break
            cur = (pm, pi, ph, pff)

        segments.reverse()

        full_nodes = [start_idx]
        full_actions = []
        for seg_nodes, seg_actions in segments:
            if len(seg_nodes) >= 2:
                full_nodes.extend(seg_nodes[1:])
            full_actions.extend(seg_actions)

        visited_deadends = [dead_idxs[i] for i in range(n) if (visited_set_mask >> i) & 1]

        action_char = {
            Action.ADVANCE: "f",
            Action.U_TURN: "b",
            Action.TURN_RIGHT: "r",
            Action.TURN_LEFT: "l",
            Action.HALT: "h",
        }
        cmd_str = "".join(action_char[a] for a in full_actions)

        real_time = 0.0
        used_ff = False
        for a in full_actions:
            if (not used_ff) and a == Action.ADVANCE:
                used_ff = True
                continue
            real_time += action_cost[a]

        return {
            "best_score": int(best_score),
            "used_time": float(round(real_time, 3)),
            "route_nodes": full_nodes,
            "route_actions": cmd_str,
            "visited_deadends": visited_deadends,
        }
