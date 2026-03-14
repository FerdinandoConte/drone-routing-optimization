import random
import heapq
import itertools
from typing import List, Tuple, Dict, Set, Optional
from .models import Point, Trip
from .utils import calculate_edge_costs, check_connectivity

class TripGenerator:
    """Generates feasible drone trips using various heuristics."""
    def __init__(self, adjacency_map: Dict[int, List[Tuple[int, float, float]]], 
                 node_coords: List[Point], max_battery: float):
        self.adj = adjacency_map
        self.coords = node_coords
        self.max_battery = max_battery
        self.total_nodes = len(node_coords)
        self.generated_trips: List[Trip] = []
        
        self.shortest_dist = {}
        self.shortest_energy = {}
        self.predecessor_paths = {}
        self.neighbors_by_dist = {}
        self.trip_cache = set()

    def precompute_shortest_paths(self):
        """Dijkstra's from every node for all-pairs shortest paths."""
        for start in range(self.total_nodes):
            dists = {i: float('inf') for i in range(self.total_nodes)}
            energies = {i: float('inf') for i in range(self.total_nodes)}
            paths = {i: [] for i in range(self.total_nodes)}
            
            dists[start], energies[start] = 0, 0
            paths[start] = [start]
            pq = [(0, start)]
            
            while pq:
                d, u = heapq.heappop(pq)
                if d > dists[u]: continue
                for v, t_cost, e_cost in self.adj[u]:
                    if dists[u] + t_cost < dists[v]:
                        dists[v] = dists[u] + t_cost
                        energies[v] = energies[u] + e_cost
                        paths[v] = paths[u] + [v]
                        heapq.heappush(pq, (dists[v], v))
            
            neighbors = []
            for target in range(self.total_nodes):
                if dists[target] != float('inf'):
                    self.shortest_dist[(start, target)] = dists[target]
                    self.shortest_energy[(start, target)] = energies[target]
                    self.predecessor_paths[(start, target)] = paths[target]
                    if target != start and target != 0:
                        neighbors.append(target)
            neighbors.sort(key=lambda n: dists[n])
            self.neighbors_by_dist[start] = neighbors

    def build_trip_from_poi(self, pois: List[int]) -> Optional[Trip]:
        """Constructs a full trip path visiting given POIs and returning to base."""
        if not pois: return None
        cache_key = tuple(sorted(pois))
        if cache_key in self.trip_cache: return None
        
        full_path = [0]
        curr, total_time, total_energy = 0, 0, 0
        
        for target in pois + [0]:
            if (curr, target) not in self.shortest_dist: return None
            total_time += self.shortest_dist[(curr, target)]
            total_energy += self.shortest_energy[(curr, target)]
            if total_energy > self.max_battery: return None
            full_path.extend(self.predecessor_paths[(curr, target)][1:])
            curr = target
            
        covered = set(full_path)
        covered.discard(0)
        self.trip_cache.add(cache_key)
        return Trip(float(total_time), covered, full_path)

    def optimize_2opt(self, seq: List[int]) -> List[int]:
        """Basic 2-opt local search."""
        if len(seq) < 2: return seq
        best_seq = seq[:]
        best_cost = self._calc_seq_cost(best_seq)
        if best_cost == float('inf'): return seq
        
        improved, iters = True, 0
        while improved and iters < 30:
            improved, iters = False, iters + 1
            for i in range(len(best_seq) - 1):
                for j in range(i + 1, len(best_seq)):
                    new_seq = best_seq[:i] + best_seq[i:j+1][::-1] + best_seq[j+1:]
                    new_cost = self._calc_seq_cost(new_seq)
                    if new_cost < best_cost:
                        best_seq, best_cost, improved = new_seq, new_cost, True
        return best_seq

    def _calc_seq_cost(self, seq: List[int]) -> float:
        if not seq: return 0.0
        cost = self.shortest_dist.get((0, seq[0]), float('inf'))
        for k in range(len(seq) - 1):
            cost += self.shortest_dist.get((seq[k], seq[k+1]), float('inf'))
        cost += self.shortest_dist.get((seq[-1], 0), float('inf'))
        return cost

    def generate_greedy(self) -> Optional[Trip]:
        start_node = random.randint(1, self.total_nodes - 1)
        path = [start_node]
        curr, energy = start_node, self.shortest_energy.get((0, start_node), float('inf'))
        if energy == float('inf'): return None
        
        while True:
            best_node = None
            for n in self.neighbors_by_dist.get(curr, []):
                if n not in path:
                    m_cost = self.shortest_energy.get((curr, n), float('inf'))
                    r_cost = self.shortest_energy.get((n, 0), float('inf'))
                    if energy + m_cost + r_cost <= self.max_battery:
                        best_node = n
                        break
            if best_node:
                path.append(best_node)
                energy += self.shortest_energy[(curr, best_node)]
                curr = best_node
            else: break
        return self.build_trip_from_poi(self.optimize_2opt(path))

    def generate_random_walk(self) -> Optional[Trip]:
        curr = random.randint(1, self.total_nodes-1)
        path = [curr]
        for _ in range(random.randint(5, 30)):
            pool = self.neighbors_by_dist.get(curr, [])[:30]
            candidate = next((c for c in pool if c not in path), None)
            if candidate:
                path.append(candidate)
                curr = candidate
            else: break
        return self.build_trip_from_poi(self.optimize_2opt(path))

    def generate_pricing_columns(self, duals: Dict[int, float], trials: int = 200) -> Optional[Trip]:
        best_trip, min_rc = None, -1e-5
        for _ in range(trials):
            curr, path, energy = 0, [0], 0.0
            while True:
                cands = []
                for n in self.neighbors_by_dist.get(curr, []):
                    if n in path: continue
                    me, re = self.shortest_energy.get((curr, n), float('inf')), self.shortest_energy.get((n, 0), float('inf'))
                    if energy + me + re <= self.max_battery:
                        score = duals.get(n, 0.0) - self.shortest_dist.get((curr, n), float('inf'))
                        cands.append((score, n, me))
                if not cands: break
                cands.sort(key=lambda x: x[0], reverse=True)
                chosen = cands[random.randint(0, min(len(cands)-1, 3))]
                path.append(chosen[1]); energy += chosen[2]; curr = chosen[1]
                if random.random() < 0.15: break
            
            res = self.build_trip_from_poi(self.optimize_2opt(path[1:]))
            if res:
                rc = res.cost - sum(duals.get(n, 0.0) for n in res.covered_nodes)
                if rc < min_rc:
                    min_rc, best_trip = rc, res
        return best_trip
