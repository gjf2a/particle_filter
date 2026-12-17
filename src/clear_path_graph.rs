use std::collections::{HashMap, VecDeque};

use ordered_float::OrderedFloat;
use serde::{Deserialize, Serialize};
use serde_with::serde_as;

use crate::{
    BitGridMap, MAX_COLLISIONS, bit_grid::BitGrid, point::GridPoint,
    search_iter::PrioritySearchIter,
};

// This data structure comes from: https://www.ieee-ras.org/ras-university/?ras_page=docs/chap3_motion_planning

#[serde_as]
#[derive(Serialize, Deserialize)]
pub struct ClearPathGraph {
    #[serde_as(as = "Vec<(_, Vec<(_, _)>)>")]
    distances: HashMap<GridPoint, HashMap<GridPoint, f64>>,
    map: BitGridMap,
}

fn set_from_to<V>(
    map: &mut HashMap<GridPoint, HashMap<GridPoint, V>>,
    from: &GridPoint,
    to: &GridPoint,
    value: V,
) {
    match map.get_mut(from) {
        Some(to_values) => {
            to_values.insert(*to, value);
        }
        None => {
            let mut to_values = HashMap::new();
            to_values.insert(*to, value);
            map.insert(*from, to_values);
        }
    }
}

impl ClearPathGraph {
    pub fn corner_graph(map: &BitGridMap) -> Self {
        let corners = map.all_corners().iter().collect::<Vec<_>>();
        Self::make_graph(&map, corners)
    }

    pub fn corner_current_graph(map: &BitGridMap, current: GridPoint) -> Option<Self> {
        find_clear_current(map, current).map(|current| {
            let mut corners = map.all_corners().iter().collect::<Vec<_>>();
            corners.push(current);
            Self::make_graph(&map, corners)
        })
    }

    pub fn corner_current_frontier_graph(map: &BitGridMap, current: GridPoint) -> Option<Self> {
        find_clear_current(map, current).map(|current| {
            let frontier = map.open_frontier_spaces();
            let mut corners = map.all_corners().iter().collect::<Vec<_>>();
            corners.push(current);
            for frontier_square in frontier.iter() {
                if !map.all_obstacles().contains(&frontier_square) {
                    corners.push(frontier_square)
                }
            }
            Self::make_graph(&map, corners)
        })
    }

    pub fn shortest_frontier_path(
        map: &BitGridMap,
        current: GridPoint,
    ) -> Option<VecDeque<GridPoint>> {
        Self::corner_current_frontier_graph(map, current)
            .and_then(|cpg| cpg.shortest_frontier_path_from(current))
    }

    pub fn longest_shortest_frontier_path(
        map: &BitGridMap,
        current: GridPoint,
    ) -> Option<VecDeque<GridPoint>> {
        Self::corner_current_frontier_graph(map, current)
            .and_then(|cpg| cpg.longest_shortest_frontier_path_from(current))
    }

    pub fn shortest_frontier_path_from(&self, current: GridPoint) -> Option<VecDeque<GridPoint>> {
        let mut searcher = self.dijkstra_searcher(current);
        searcher
            .by_ref()
            .find(|p| self.map.all_frontier_spaces().contains(p))
            .map(|p| searcher.path_back_from(&p))
    }

    pub fn longest_shortest_frontier_path_from(
        &self,
        current: GridPoint,
    ) -> Option<VecDeque<GridPoint>> {
        let mut searcher = self.dijkstra_searcher(current);
        searcher
            .by_ref()
            .filter(|p| self.map.all_frontier_spaces().contains(p))
            .last()
            .map(|p| searcher.path_back_from(&p))
    }

    pub fn dijkstra_searcher(
        &self,
        current: GridPoint,
    ) -> PrioritySearchIter<
        OrderedFloat<f64>,
        GridPoint,
        impl FnMut(&GridPoint) -> Vec<(GridPoint, OrderedFloat<f64>)>,
        impl Fn(&GridPoint) -> OrderedFloat<f64>,
    > {
        PrioritySearchIter::dijkstra(current, |s| {
            self.distances.get(&s).map_or(vec![], |distances| {
                distances
                    .iter()
                    .map(|(p, c)| (*p, OrderedFloat(*c)))
                    .collect()
            })
        })
    }

    pub fn num_nodes(&self) -> usize {
        self.distances.len()
    }

    pub fn num_edges(&self) -> usize {
        self.distances
            .values()
            .map(|edges| edges.len())
            .sum::<usize>()
            / 2
    }

    pub fn max_num_edges(&self) -> usize {
        let n = self.num_nodes();
        n * (n - 1) / 2
    }

    fn make_graph(map: &BitGridMap, vertices: Vec<GridPoint>) -> Self {
        let mut distances = HashMap::new();
        for i in 0..vertices.len() {
            for j in (i + 1)..vertices.len() {
                if map.clear_path_between(&vertices[i], &vertices[j]) {
                    let distance = vertices[i].euclidean_distance(vertices[j]);
                    set_from_to(&mut distances, &vertices[i], &vertices[j], distance);
                    set_from_to(&mut distances, &vertices[j], &vertices[i], distance);
                }
            }
        }
        assert!(distances.len() <= vertices.len());
        Self {
            distances,
            map: map.clone(),
        }
    }

    pub fn edges_from(&self, p: &GridPoint) -> impl Iterator<Item = (&GridPoint, &f64)> {
        // From https://users.rust-lang.org/t/how-to-return-an-empty-iterator-if-my-vector-isnt-found/100248
        self.distances.get(p).into_iter().flatten()
    }

    pub fn vertices(&self) -> impl Iterator<Item = &GridPoint> {
        self.distances.keys()
    }

    pub fn is_connected(&self) -> bool {
        let vertices = self.vertices().collect::<BitGrid>();
        match vertices.iter().next() {
            None => true,
            Some(start) => {
                let mut visited = BitGrid::default();
                let mut pending = vec![start];
                while let Some(current) = pending.pop() {
                    if !visited.contains(&current) {
                        visited.insert(current);
                        for (neighbor, _) in self.edges_from(&current) {
                            pending.push(*neighbor);
                        }
                    }
                }
                visited == vertices
            }
        }
    }
}

fn find_clear_current(map: &BitGridMap, current: GridPoint) -> Option<GridPoint> {
    let collisions = &map.grid_shadow(current) & map.all_obstacles();
    if collisions.len() <= MAX_COLLISIONS {
        Some(current)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use crate::{BitGridMap, clear_path_graph::ClearPathGraph};

    const TEST_MAP_316: &str = r#"{"obstacles":{"bits":{"bits":[216172783188049920,35701915648,549755813921,18014398509481984,274877923328,2251799813718016,72057594037927936,0,0,9223372036854775808,0,2305843009213693952,8796093022210,536870912,162160372911964208]},"bounds":{"min":{"coords":[-15,-21]},"max":{"coords":[24,2]}}},"spaces":{"bits":{"bits":[9223372036984799232,9006312343995391,17293259623443853056,1125075206013439,18446726482060247024,17870424058894221375,18445618105116786175,18158654434844835855,18446743938451636223,18176105883602192143,18446744009284517887,18412967076504265215,18446744057066553343,13835620902156329087,18311631686976081919,70300827910175,2305843009219952671,0]},"bounds":{"min":{"coords":[-16,-22]},"max":{"coords":[25,3]}}},"shadow":{"bits":{"bits":[4685252]},"bounds":{"min":{"coords":[-2,-2]},"max":{"coords":[2,2]}}},"square_size_m":0.1,"brand_new":false,"space_contiguous":true}"#;

    #[test]
    fn test_build_graph() {
        let map: BitGridMap = serde_json::from_str(TEST_MAP_316).unwrap();
        let graph = ClearPathGraph::corner_graph(&map);
        assert_eq!(graph.num_nodes(), 38);
        assert_eq!(graph.num_edges(), 445);
        assert_eq!(graph.max_num_edges(), 703);
        assert!(graph.is_connected());
    }

    #[test]
    fn test_graph_json() {
        let map: BitGridMap = serde_json::from_str(TEST_MAP_316).unwrap();
        let graph = ClearPathGraph::corner_graph(&map);
        let json = serde_json::to_string(&graph).unwrap();
        println!("{json}");
        println!("{}", graph.vertices().count());
    }
}
