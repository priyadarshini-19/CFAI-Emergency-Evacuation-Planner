# ==========================================================
# Emergency_Evacuation_Path_Planner
# AI MINI PROJECT (CO1 - CO6 ENHANCED)
# ==========================================================

import tkinter as tk
from tkinter import ttk
from collections import deque
import heapq

# ==========================================================
# GRAPH (7 AREAS)
# ==========================================================

graph = {
    'Main Entrance': {'Reception': 2},

    'Reception': {
        'Main Entrance': 2,
        'Waiting Hall': 2,
        'OPD': 3
    },

    'Waiting Hall': {
        'Reception': 2,
        'Pharmacy': 2,
        'Safe Zone': 3
    },

    'OPD': {
        'Reception': 3,
        'General Ward': 4
    },

    'General Ward': {
        'OPD': 4,
        'ICU': 3
    },

    'ICU': {
        'General Ward': 3,
        'Safe Zone': 2
    },

    'Pharmacy': {
        'Waiting Hall': 2,
        'Safe Zone': 2
    },

    'Safe Zone': {}
}

# ==========================================================
# HEURISTIC (A*)
# ==========================================================

heuristic = {
    'Main Entrance': 6,
    'Reception': 5,
    'Waiting Hall': 4,
    'OPD': 4,
    'General Ward': 3,
    'ICU': 2,
    'Pharmacy': 3,
    'Safe Zone': 0
}

# ==========================================================
# BLOCKED PATHS (CSP STYLE CONSTRAINT)
# ==========================================================

blocked_edges = {
    ('OPD', 'General Ward'),   # blocked route example
    ('General Ward', 'ICU')    # partially blocked (danger/closed)
}

def is_blocked(u, v):
    return (u, v) in blocked_edges or (v, u) in blocked_edges

# ==========================================================
# BAYES RULE (BRIEF HAZARD UPDATE)
# P(H|E) = (P(E|H)*P(H)) / P(E)
# Simplified update for demo AI
# ==========================================================

hazard_prob = {
    'ICU': 0.85,
    'General Ward': 0.60,
    'OPD': 0.45
}

def bayes_update(node, evidence_factor=0.6):
    """
    Simple Bayesian update:
    increases hazard probability if evidence exists
    """
    if node in hazard_prob:
        prior = hazard_prob[node]
        likelihood = evidence_factor
        evidence = 0.5

        posterior = (likelihood * prior) / evidence
        hazard_prob[node] = min(1.0, posterior)

# ==========================================================
# PATH RECONSTRUCTION
# ==========================================================

def reconstruct_path(parent, start, goal):
    path = []
    current = goal

    while current is not None:
        path.append(current)
        current = parent.get(current)

    path.reverse()

    if path and path[0] == start:
        return path
    return []

# ==========================================================
# BFS (BLOCK AWARE)
# ==========================================================

def bfs(start, goal):
    queue = deque([start])
    visited = {start}
    parent = {start: None}
    expanded = 0

    while queue:
        node = queue.popleft()
        expanded += 1

        if node == goal:
            return reconstruct_path(parent, start, goal), expanded

        for neighbor in graph[node]:
            if neighbor not in visited and not is_blocked(node, neighbor):
                visited.add(neighbor)
                parent[neighbor] = node
                queue.append(neighbor)

    return [], expanded

# ==========================================================
# DFS (BLOCK AWARE)
# ==========================================================

def dfs(start, goal):
    stack = [start]
    visited = set()
    parent = {start: None}
    expanded = 0

    while stack:
        node = stack.pop()

        if node in visited:
            continue

        visited.add(node)
        expanded += 1

        if node == goal:
            return reconstruct_path(parent, start, goal), expanded

        for neighbor in graph[node]:
            if neighbor not in visited and not is_blocked(node, neighbor):
                if neighbor not in parent:
                    parent[neighbor] = node
                stack.append(neighbor)

    return [], expanded
# ==========================================================
# UCS (BLOCK AWARE)
# ==========================================================

def ucs(start, goal):
    pq = [(0, start)]
    visited = set()
    parent = {start: None}
    cost = {start: 0}
    expanded = 0

    while pq:
        current_cost, node = heapq.heappop(pq)

        if node in visited:
            continue

        visited.add(node)
        expanded += 1

        if node == goal:
            return reconstruct_path(parent, start, goal), current_cost, expanded

        for neighbor, weight in graph[node].items():
            if is_blocked(node, neighbor):
                continue

            new_cost = current_cost + weight

            if neighbor not in cost or new_cost < cost[neighbor]:
                cost[neighbor] = new_cost
                parent[neighbor] = node
                heapq.heappush(pq, (new_cost, neighbor))

    return [], 0, expanded

# ==========================================================
# A* SEARCH (WITH BLOCK + BAYES HAZARD)
# ==========================================================

def astar(start, goal):
    pq = [(0, start)]
    parent = {start: None}
    g_cost = {start: 0}
    visited = set()
    expanded = 0

    # Apply Bayes update before search (AI learning step)
    for node in hazard_prob:
        bayes_update(node)

    while pq:
        _, node = heapq.heappop(pq)

        if node in visited:
            continue

        visited.add(node)
        expanded += 1

        if node == goal:
            return reconstruct_path(parent, start, goal), g_cost[node], expanded

        for neighbor, weight in graph[node].items():

            if is_blocked(node, neighbor):
                continue

            risk_penalty = hazard_prob.get(neighbor, 0) * 10

            new_cost = g_cost[node] + weight + risk_penalty

            if neighbor not in g_cost or new_cost < g_cost[neighbor]:
                g_cost[neighbor] = new_cost
                parent[neighbor] = node

                priority = new_cost + heuristic[neighbor]
                heapq.heappush(pq, (priority, neighbor))

    return [], 0, expanded

# ==========================================================
# AI BEST PATH SELECTOR
# ==========================================================

def best_path(bfs_path, ucs_path, a_path):
    paths = [p for p in [bfs_path, ucs_path, a_path] if p]
    if not paths:
        return []
    return min(paths, key=len)

# ==========================================================
# DANGER CHECK
# ==========================================================

def is_danger(node):
    return node in hazard_prob and hazard_prob[node] >= 0.7

# ==========================================================
# GUI
# ==========================================================

class EmergencyPlanner:

    def __init__(self, root):
        self.root = root
        root.title("Emergency Evacuation Path Planner")
        root.geometry("950x700")

        tk.Label(root,
                 text="Emergency Evacuation Path Planner",
                 font=("Arial", 18, "bold")).pack(pady=10)

        frame = tk.Frame(root)
        frame.pack()

        self.location = ttk.Combobox(frame,
                                     values=list(graph.keys()),
                                     width=30)
        self.location.grid(row=0, column=1)
        self.location.current(0)

        tk.Button(root,
                  text="Run Planner",
                  bg="lightgreen",
                  command=self.run).pack(pady=10)

        self.output = tk.Text(root, width=120, height=30)
        self.output.pack()

    # ======================================================
    # RUN FUNCTION
    # ======================================================

    def run(self):
        self.output.delete(1.0, tk.END)

        start = self.location.get()
        goal = "Safe Zone"

        self.output.insert(tk.END, "🚨 EMERGENCY EVACUATION REPORT 🚨\n\n")

        bfs_path, _ = bfs(start, goal)
        dfs_path, _ = dfs(start, goal)
        ucs_path, _, _ = ucs(start, goal)
        a_path, _, _ = astar(start, goal)

        self.output.insert(tk.END, "🔵 BFS:\n" + " -> ".join(bfs_path) + "\n\n")
        self.output.insert(tk.END, "🟣 DFS:\n" + " -> ".join(dfs_path) + "\n\n")
        self.output.insert(tk.END, "🟢 UCS:\n" + " -> ".join(ucs_path) + "\n\n")
        self.output.insert(tk.END, "🔴 A*:\n" + " -> ".join(a_path) + "\n\n")

        best = best_path(bfs_path, ucs_path, a_path)
        self.output.insert(tk.END, "🤖 BEST PATH:\n" + " -> ".join(best) + "\n\n")

        self.output.insert(tk.END, "🚫 BLOCKED PATHS ACTIVE\n")
        for u, v in blocked_edges:
            self.output.insert(tk.END, f"❌ {u} ↔ {v}\n")

        self.output.insert(tk.END, "\n🚨 UPDATED BAYES HAZARD LEVELS:\n")
        for node, prob in hazard_prob.items():
            color = "🔴" if prob >= 0.7 else "🟠"
            self.output.insert(tk.END, f"{color} {node}: {int(prob*100)}%\n")

        self.output.insert(tk.END, "\n🔥 EVACUATION COMPLETE\n")

# ==========================================================
# MAIN
# ==========================================================

if __name__ == "__main__":
    root = tk.Tk()
    app = EmergencyPlanner(root)
    root.mainloop()