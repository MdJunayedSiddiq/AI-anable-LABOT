"""
layout_planner.py
=================
Cognitive Labot — Breadboard Layout Optimizer (Fixed Power Rail & V1 Engine)
United International University
"""

import os, random, math, re
import itertools
from collections import defaultdict
from typing import Dict, List, Tuple, Optional, Set

# ─────────────────────────────────────────────────────────────────────────────
# SECTION 1: BOARD CONSTANTS (12-ROW MATRIX GRID)
# ─────────────────────────────────────────────────────────────────────────────
ROWS    = list("ABCDEFGHIJKL") # Row 1=A (Positive), Row 12=L (GND)
N_ROWS  = len(ROWS)          
N_COLS  = 28                 
ROW_IDX = {r: i for i, r in enumerate(ROWS)}

# ─────────────────────────────────────────────────────────────────────────────
# SECTION 2: NETLIST INPUT
# ─────────────────────────────────────────────────────────────────────────────
NETLIST = {
    "components": [
        {"ref": "V1", "value": "9V"},
        {"ref": "R1", "value": "1k"},
        {"ref": "R2", "value": "2.2k"},
        {"ref": "R3", "value": "3.3k"},
        {"ref": "L1", "value": "10mH"},
        {"ref": "C1", "value": "10uF"},
        {"ref": "C2", "value": "22uF"},
    ],
    "nets": {
        "GND":   [{"ref": "V1", "pin": "1"}, {"ref": "C1", "pin": "1"}, {"ref": "L1", "pin": "1"}, {"ref": "C2", "pin": "1"}],
        "Node1": [{"ref": "V1", "pin": "2"}, {"ref": "R1", "pin": "1"}],
        "Node2": [{"ref": "R1", "pin": "2"}, {"ref": "C1", "pin": "2"}, {"ref": "R2", "pin": "1"}],
        "Node3": [{"ref": "R2", "pin": "2"}, {"ref": "R3", "pin": "1"}],
        "Node4": [{"ref": "R3", "pin": "2"}, {"ref": "C2", "pin": "2"}, {"ref": "L1", "pin": "2"}],
    },
}

def parse_netlist(netlist: dict):
    raw = netlist.get("components", [])
    components = [c["ref"] for c in raw if not c["ref"].upper().startswith("GND")]
    nets = {}
    for net_name, nodes in netlist.get("nets", {}).items():
        nets[net_name] = [(n["ref"], n["pin"]) for n in nodes if n["ref"] in components]
    seen = defaultdict(list)
    for net_name, nodes in netlist["nets"].items():
        for n in nodes:
            if n["ref"] in components:
                seen[n["ref"]].append((n["pin"], net_name))
    pin_map = {}
    for ref in components:
        entries = sorted(seen[ref], key=lambda x: x[0])
        if len(entries) >= 2:
            pin_map[ref] = (entries[0][1], entries[1][1])
        elif entries:
            pin_map[ref] = (entries[0][1], entries[0][1])
    return components, pin_map, nets

COMPONENTS, PIN_MAP, NETS = parse_netlist(NETLIST)
NET_NAMES = list(NETS.keys())
Placement = Dict[str, Tuple[str, int, str, int]]

# Dynamically find which net is the Positive Source (V1 pin 2)
def get_positive_net():
    for net, nodes in NETLIST["nets"].items():
        if net.upper() == "GND": continue
        for n in nodes:
            if n["ref"].upper() == "V1":
                return net
    return "Node1"

# ─────────────────────────────────────────────────────────────────────────────
# SECTION 3: CALCULATION & METRICS ENGINE
# ─────────────────────────────────────────────────────────────────────────────
def circuit_bounded_area(pl: Placement) -> int:
    if not pl: return 0
    rows = [ROW_IDX[r] for v in pl.values() for r in (v[0], v[2])]
    cols = [c for v in pl.values() for c in (v[1], v[3])]
    return (max(rows) - min(rows) + 1) * (max(cols) - min(cols) + 1)

def wire_list(pl: Placement) -> List[dict]:
    wires = []
    net_rows = defaultdict(set)
    for ref, (r1, c1, r2, c2) in pl.items():
        n1, n2 = PIN_MAP[ref]
        net_rows[n1].add(r1)
        net_rows[n2].add(r2)
        
    blocked_holes = set()
    for r1, c1, r2, c2 in pl.values():
        blocked_holes.add((r1, c1))
        blocked_holes.add((r2, c2))

    for net_name, rows_set in net_rows.items():
        if len(rows_set) > 1:
            sorted_rows = sorted(list(rows_set), key=lambda r: ROW_IDX[r])
            for i in range(len(sorted_rows) - 1):
                rA, rB = sorted_rows[i], sorted_rows[i+1]
                
                # Scan horizontally starting from Col 1 to find an empty magnetic hole
                safe_col = 1
                while (rA, safe_col) in blocked_holes or (rB, safe_col) in blocked_holes:
                    safe_col += 1
                
                wires.append({
                    "net": net_name,
                    "from": (rA, safe_col),
                    "to": (rB, safe_col),
                    "length": abs(ROW_IDX[rA] - ROW_IDX[rB])
                })
                # Lock these holes so nothing stacks on them
                blocked_holes.add((rA, safe_col))
                blocked_holes.add((rB, safe_col))
    return wires

def erc_check(pl: Placement) -> List[str]:
    errors = []
    hole_occupancy = defaultdict(list)
    for ref, (r1, c1, r2, c2) in pl.items():
        hole_occupancy[(r1, c1)].append(ref)
        hole_occupancy[(r2, c2)].append(ref)
        
        # FIXED RULE: V1 spans from A to L, so we exempt it from the strict 1-pitch check.
        # ALL OTHER components must have exactly a 1-row gap.
        if ref != "V1" and abs(ROW_IDX[r1] - ROW_IDX[r2]) != 1:
            errors.append(f"Component {ref} violates 1-pitch rule: Row {r1} to Row {r2}")
            
    for hole, comps in hole_occupancy.items():
        if len(comps) > 1:
            errors.append(f"Collision at {hole} shared by {comps}")
    return errors

# ─────────────────────────────────────────────────────────────────────────────
# SECTION 4: DFS PATHFINDING ENGINE (STRICT ADJACENCY + FIXED V1 RAILS)
# ─────────────────────────────────────────────────────────────────────────────
def find_valid_row_sequence(positive_net: str):
    required_pairs = set()
    for comp in COMPONENTS:
        # V1 is already fixed to the top/bottom rails, do not force the DFS to connect them
        if comp != "V1":
            required_pairs.add(frozenset(PIN_MAP[comp]))
    
    def dfs(seq):
        if len(seq) == 12:
            if seq[11] != "GND": return None # Enforce Bottom Row 12 = GND
            found_pairs = set(frozenset([seq[i], seq[i+1]]) for i in range(11))
            if required_pairs.issubset(found_pairs): return seq
            return None
            
        missing_pairs = required_pairs - set(frozenset([seq[i], seq[i+1]]) for i in range(len(seq)-1))
        current = seq[-1]
        
        candidates = set()
        for p in missing_pairs:
            plist = list(p)
            if len(plist) == 2:
                if plist[0] == current: candidates.add(plist[1])
                elif plist[1] == current: candidates.add(plist[0])
            elif len(plist) == 1:
                if plist[0] == current: candidates.add(plist[0])
        
        if not candidates:
            candidates = set(NET_NAMES)
            
        if len(seq) == 11:
            return dfs(seq + ["GND"])
            
        for nxt in list(candidates):
            res = dfs(seq + [nxt])
            if res: return res
            
        for nxt in set(NET_NAMES) - candidates:
            res = dfs(seq + [nxt])
            if res: return res
            
        return None
        
    return dfs([positive_net]) # Enforce Top Row 1 = Positive

def compute_automated_hybrid_placement() -> Tuple[Placement, List[str]]:
    positive_net = get_positive_net()
    
    valid_row_setup = find_valid_row_sequence(positive_net)
    if not valid_row_setup:
        return {}, ["Mathematical Impossibility: No valid path found."]

    component_rows = {}
    for comp in COMPONENTS:
        n1, n2 = PIN_MAP[comp]
        # V1 is explicitly assigned to the Positive rail (Row A) and GND rail (Row L)
        if comp == "V1":
            r1 = "A" if n1 == positive_net else "L"
            r2 = "L" if r1 == "A" else "A"
            component_rows[comp] = (r1, r2)
            continue
            
        # Normal components snap to their 1-pitch adjacent rows
        for i in range(11):
            if valid_row_setup[i] == n1 and valid_row_setup[i+1] == n2:
                component_rows[comp] = (ROWS[i], ROWS[i+1]); break
            elif valid_row_setup[i] == n2 and valid_row_setup[i+1] == n1:
                component_rows[comp] = (ROWS[i+1], ROWS[i]); break

    best_area = float('inf')
    best_placement = {}
    
    # Pack columns to avoid hole collisions
    for cols in itertools.product(range(1, 6), repeat=len(COMPONENTS)):
        candidate_pl = {}
        for idx, comp in enumerate(COMPONENTS):
            r1, r2 = component_rows[comp]
            c = cols[idx]
            candidate_pl[comp] = (r1, c, r2, c)
            
        if len(erc_check(candidate_pl)) == 0:
            area = circuit_bounded_area(candidate_pl)
            if area < best_area:
                best_area = area
                best_placement = candidate_pl

    return best_placement, list(valid_row_setup)

# ─────────────────────────────────────────────────────────────────────────────
# SECTION 5: BASELINE NET-WALKING CONVERTER
# ─────────────────────────────────────────────────────────────────────────────
def get_net_walking_baseline(valid_row_setup: list, positive_net: str) -> Placement:
    component_rows = {}
    for comp in COMPONENTS:
        n1, n2 = PIN_MAP[comp]
        if comp == "V1":
            r1 = "A" if n1 == positive_net else "L"
            r2 = "L" if r1 == "A" else "A"
            component_rows[comp] = (r1, r2)
            continue
            
        for i in range(11):
            if valid_row_setup[i] == n1 and valid_row_setup[i+1] == n2:
                component_rows[comp] = (ROWS[i], ROWS[i+1]); break
            elif valid_row_setup[i] == n2 and valid_row_setup[i+1] == n1:
                component_rows[comp] = (ROWS[i+1], ROWS[i]); break

    net_walking_pl = {}
    for idx, comp in enumerate(COMPONENTS):
        r1, r2 = component_rows[comp]
        net_walking_pl[comp] = (r1, idx + 1, r2, idx + 1)
    return net_walking_pl

# ─────────────────────────────────────────────────────────────────────────────
# SECTION 6: COMBINED OUTPUT INTERFACE
# ─────────────────────────────────────────────────────────────────────────────
def print_robot_coords(pl: Placement, row_sequence: list):
    print(f"\n{'═'*78}")
    print(f"  COMBINED LABOT EXECUTION COORDINATES (NON-STACKING MAGNETIC GRID)")
    print(f"{'═'*78}")
    print(f"  [ROW MATRIX VALIDATION]")
    print(f"  Row 1  (A) : {row_sequence[0]} (Locked Positive)")
    print(f"  Row 12 (L) : {row_sequence[11]} (Locked GND)")
    
    print(f"\n  [PHYSICAL COMPONENTS — STRICTLY 1-PITCH GAP (Except V1 Power)]")
    print(f"  {'Comp':<6}{'Pin 1 Hole (X, Y)':<22}{'Pin 2 Hole (X, Y)':<22}{'Row Map'}")
    print(f"  {'-'*72}")
    for ref in sorted(COMPONENTS):
        r1, c1, r2, c2 = pl[ref]
        p1 = f"{r1}{c1} (X={c1-1}, Y={ROW_IDX[r1]})"
        p2 = f"{r2}{c2} (X={c2-1}, Y={ROW_IDX[r2]})"
        print(f"  {ref:<6}{p1:<22}{p2:<22}Row {r1} to Row {r2}")
        
    print(f"\n  [MAGNETIC JUMPER WIRES — SEPARATE HOLE ROUTING]")
    print(f"  {'Net':<8}{'From Hole (X, Y)':<22}{'To Hole (X, Y)':<22}{'Cut Length'}")
    print(f"  {'-'*72}")
    wires = wire_list(pl)
    if not wires:
        print("  No internal jumper wires required.")
    else:
        for w in wires:
            rA, cA = w["from"]
            rB, cB = w["to"]
            frm = f"{rA}{cA} (X={cA-1}, Y={ROW_IDX[rA]})"
            to = f"{rB}{cB} (X={cB-1}, Y={ROW_IDX[rB]})"
            print(f"  {w['net']:<8}{frm:<22}{to:<22}{w['length']} units")
    print(f"{'═'*78}")

def main():
    print("█" * 70)
    print("  Cognitive Labot — Breadboard Layout Optimization Pipeline")
    print("█" * 70)

    print("  [ENGINE] Executing DFS 1-Pitch Pathfinding...", flush=True)
    automated_hybrid_pl, row_sequence = compute_automated_hybrid_placement()
    
    if not automated_hybrid_pl:
        print(f"\n [CRITICAL ERROR] {row_sequence[0]}")
        return

    positive_net = get_positive_net()
    nw_pl = get_net_walking_baseline(row_sequence, positive_net)
    nw_area = circuit_bounded_area(nw_pl)
    hybrid_area = circuit_bounded_area(automated_hybrid_pl)
    
    if hybrid_area < nw_area:
        print(f"\n[DECISION] Optimization compressed bounded area down to {hybrid_area} holes.")
        final_pl = automated_hybrid_pl
    else:
        final_pl = nw_pl

    print_robot_coords(final_pl, row_sequence)

if __name__ == '__main__':
    main()