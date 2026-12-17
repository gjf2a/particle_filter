use std::{
    fmt::Display,
    iter::Sum,
    ops::{
        Add, AddAssign, BitOr, Div, DivAssign, Index, IndexMut, Mul, MulAssign, Neg, Sub, SubAssign,
    },
    str::FromStr,
};

use itertools::Itertools;
use serde::{Deserialize, Serialize};

use crate::{
    angle::{Angle, Radians},
    bit_grid::{ColumnMajorCoordIter, NumType, RowMajorCoordIter, span},
    pt,
};

pub type GridPoint = Point<i64, 2>;
pub type FloatPoint = Point<f64, 2>;

#[derive(Serialize, Deserialize, Copy, Clone, Debug, Eq, PartialEq, Hash, Ord, PartialOrd)]
pub struct Point<N: NumType, const S: usize> {
    #[serde(with = "serde_arrays")]
    coords: [N; S],
}

impl<N: NumType, const S: usize> Display for Point<N, S> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let joined = self.coords.map(|n| format!("{n}")).join(",");
        write!(f, "({joined})")
    }
}

impl<N: NumType, const S: usize> FromStr for Point<N, S> {
    type Err = anyhow::Error;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let s = s.trim();
        let parts = s[1..s.len() - 1].split(',').collect::<Vec<_>>();
        if parts.len() == S {
            parts
                .iter()
                .map(|s| {
                    Ok(s.trim()
                        .parse::<N>()
                        .map_err(|_| anyhow::anyhow!("Parse error when parsing '{s}'"))?)
                })
                .collect()
        } else {
            Err(anyhow::anyhow!(
                "Expecting {S} values, but received {} values instead from {}",
                parts.len(),
                s
            ))
        }
    }
}

impl<N: NumType, const S: usize> FromIterator<N> for Point<N, S> {
    fn from_iter<T: IntoIterator<Item = N>>(iter: T) -> Self {
        let mut result = Self::default();
        for (i, n) in (0..S).zip(iter) {
            result[i] = n;
        }
        result
    }
}

impl<N: NumType, const S: usize> Point<N, S> {
    pub fn new(coords: [N; S]) -> Self {
        Self { coords }
    }

    pub fn sum_squared_differences(&self, other: Point<N, S>) -> N {
        (0..S)
            .map(|i| {
                let difference = self[i] - other[i];
                difference * difference
            })
            .sum()
    }

    pub fn euclidean_distance(&self, other: Point<N, S>) -> f64 {
        (0..S)
            .map(|i| ((self[i] - other[i]).to_f64().expect("Shouldn't happen")).powf(2.0))
            .sum::<f64>()
            .sqrt()
    }

    pub fn manhattan_distance(&self, other: Point<N, S>) -> N {
        (0..S).map(|i| abs_difference(self[i], other[i])).sum()
    }

    pub fn iter(&self) -> impl Iterator<Item = N> {
        self.coords.iter().copied()
    }

    pub fn dot(&self, other: &Point<N, S>) -> N {
        self.coords
            .iter()
            .zip(other.iter())
            .map(|(x, y)| *x * y)
            .sum()
    }

    pub fn element_max(&self, other: &Point<N, S>) -> Point<N, S> {
        self.iter()
            .zip(other.iter())
            .map(|(a, b)| if a < b { b } else { a })
            .collect()
    }

    pub fn element_min(&self, other: &Point<N, S>) -> Point<N, S> {
        self.iter()
            .zip(other.iter())
            .map(|(a, b)| if a < b { a } else { b })
            .collect()
    }
}

impl<N: NumType, const S: usize> From<N> for Point<N, S> {
    fn from(value: N) -> Self {
        Self { coords: [value; S] }
    }
}

macro_rules! impl_point_iter {
    ($numtype:tt) => {
        impl Point<$numtype, 2> {
            pub fn point_iter(&self, end: &Self) -> impl Iterator<Item = Point<$numtype, 2>> {
                (self[1]..=end[1]).flat_map(|y| (self[0]..=end[0]).map(move |x| Point::new([x, y])))
            }
        }
    };
}

impl_point_iter!(i64);
impl_point_iter!(u64);

const OFFSETS: [i64; 3] = [-1, 0, 1];

pub fn manhattan_offsets<const S: usize>() -> impl Iterator<Item = Point<i64, S>> {
    OFFSETS
        .iter()
        .copied()
        .permutations(S)
        .filter(|c| c.iter().filter(|n| **n != 0).count() == 1)
        .map(|v| {
            let mut values = [0; S];
            for i in 0..S {
                values[i] = v[i];
            }
            Point::<i64, S>::new(values)
        })
}

impl<const S: usize> Point<i64, S> {
    pub fn manhattan_neighbors(&self) -> impl Iterator<Item = Point<i64, S>> + use<'_, S> {
        manhattan_offsets().map(|offset| *self + offset)
    }
}

pub fn abs_difference<N: NumType>(a: N, b: N) -> N {
    if a < b { b - a } else { a - b }
}

impl<N: NumType, const S: usize> Index<usize> for Point<N, S> {
    type Output = N;

    fn index(&self, index: usize) -> &Self::Output {
        &self.coords[index]
    }
}

impl<N: NumType, const S: usize> IndexMut<usize> for Point<N, S> {
    fn index_mut(&mut self, index: usize) -> &mut Self::Output {
        &mut self.coords[index]
    }
}

impl<N: NumType, const S: usize> Default for Point<N, S> {
    fn default() -> Self {
        Self {
            coords: [N::default(); S],
        }
    }
}

impl<N: NumType, const S: usize> Add for Point<N, S> {
    type Output = Self;

    fn add(self, rhs: Self) -> Self::Output {
        let mut result = self;
        result += rhs;
        result
    }
}

impl<N: NumType> Add<(N, N)> for Point<N, 2> {
    type Output = Self;

    fn add(self, rhs: (N, N)) -> Self::Output {
        pt!(self[0] + rhs.0, self[1] + rhs.1)
    }
}

impl<N: NumType, const S: usize> AddAssign for Point<N, S> {
    fn add_assign(&mut self, rhs: Self) {
        for i in 0..S {
            self[i] += rhs[i];
        }
    }
}

impl<N: NumType, const S: usize> Sum for Point<N, S> {
    fn sum<I: Iterator<Item = Self>>(iter: I) -> Self {
        let mut total = Point::default();
        for p in iter {
            total += p;
        }
        total
    }
}

macro_rules! create_sub_signed {
    ($numtype:tt) => {
        impl<const S: usize> Neg for Point<$numtype, S> {
            type Output = Self;

            fn neg(self) -> Self::Output {
                let mut result = Self::default();
                for i in 0..S {
                    result[i] = -self[i];
                }
                result
            }
        }

        impl<const S: usize> Sub for Point<$numtype, S> {
            type Output = Self;

            fn sub(self, rhs: Self) -> Self::Output {
                self + -rhs
            }
        }

        impl<const S: usize> SubAssign for Point<$numtype, S> {
            fn sub_assign(&mut self, rhs: Self) {
                *self += -rhs;
            }
        }
    };
}

create_sub_signed!(isize);
create_sub_signed!(i64);
create_sub_signed!(i32);
create_sub_signed!(i16);
create_sub_signed!(i8);

create_sub_signed!(f64);
create_sub_signed!(f32);

// Guaranteed to avoid underflow
macro_rules! create_sub_unsigned {
    ($numtype:tt) => {
        impl<const S: usize> SubAssign for Point<$numtype, S> {
            fn sub_assign(&mut self, rhs: Self) {
                for i in 0..S {
                    if self[i] > rhs[i] {
                        self[i] -= rhs[i];
                    } else {
                        self[i] = 0;
                    }
                }
            }
        }

        impl<const S: usize> Sub for Point<$numtype, S> {
            type Output = Self;

            fn sub(self, rhs: Self) -> Self::Output {
                let mut result = self;
                result -= rhs;
                result
            }
        }
    };
}

create_sub_unsigned!(usize);
create_sub_unsigned!(u64);
create_sub_unsigned!(u32);
create_sub_unsigned!(u16);
create_sub_unsigned!(u8);

impl<N: NumType, const S: usize> Mul<N> for Point<N, S> {
    type Output = Self;

    fn mul(self, rhs: N) -> Self::Output {
        let mut result = self;
        result *= rhs;
        result
    }
}

impl<N: NumType, const S: usize> MulAssign<N> for Point<N, S> {
    fn mul_assign(&mut self, rhs: N) {
        for i in 0..S {
            self[i] *= rhs;
        }
    }
}

impl<const S: usize> Mul<f64> for Point<i64, S> {
    type Output = Self;

    fn mul(self, rhs: f64) -> Self::Output {
        let mut result = self;
        for i in 0..S {
            result[i] = (result[i] as f64 * rhs) as i64;
        }
        result
    }
}

impl<N: NumType, const S: usize> DivAssign<N> for Point<N, S> {
    fn div_assign(&mut self, rhs: N) {
        for i in 0..S {
            self[i] /= rhs;
        }
    }
}

impl<N: NumType, const S: usize> Div<N> for Point<N, S> {
    type Output = Self;

    fn div(self, rhs: N) -> Self::Output {
        let mut result = self;
        result /= rhs;
        result
    }
}

#[derive(Serialize, Deserialize, Default, Clone, Copy, Debug, Eq, PartialEq)]
#[serde(bound(serialize = "N: NumType", deserialize = "N: NumType"))]
pub struct BoundingBox<N: NumType> {
    min: Point<N, 2>,
    max: Point<N, 2>,
}

impl<N: NumType> BoundingBox<N> {
    pub fn new(min: Point<N, 2>, max: Point<N, 2>) -> Self {
        Self { min, max }
    }

    pub fn observe(&mut self, p: &Point<N, 2>) {
        self.min = self.min.element_min(&p);
        self.max = self.max.element_max(&p);
    }

    pub fn min(&self) -> Point<N, 2> {
        self.min
    }

    pub fn max(&self) -> Point<N, 2> {
        self.max
    }

    pub fn singular(&self) -> bool {
        self.min == self.max
    }

    pub fn center(&self) -> Point<N, 2> {
        (self.min + self.max) / (N::one() + N::one())
    }

    pub fn in_bounds(&self, p: &Point<N, 2>) -> bool {
        self.min[0] <= p[0] && p[0] <= self.max[0] && self.min[1] <= p[1] && p[1] <= self.max[1]
    }

    pub fn grow(&mut self, growth: N) {
        assert!(growth > N::zero());
        self.min[0] -= growth;
        self.min[1] -= growth;
        self.max[0] += growth;
        self.max[1] += growth;
    }
}

impl BoundingBox<i64> {
    pub fn width(&self) -> u64 {
        span(self.min[0], self.max[0])
    }

    pub fn height(&self) -> u64 {
        span(self.min[1], self.max[1])
    }

    pub fn area(&self) -> u64 {
        self.width() * self.height()
    }

    pub fn col_major_coord_iter(&self) -> ColumnMajorCoordIter {
        ColumnMajorCoordIter::new(self.min()[0], self.min()[1], self.width(), self.height())
    }

    pub fn row_major_coord_iter(&self) -> RowMajorCoordIter {
        RowMajorCoordIter::new(self.min()[0], self.min()[1], self.width(), self.height())
    }
}

impl BoundingBox<f64> {
    pub fn width(&self) -> f64 {
        self.max[0] - self.min[0]
    }

    pub fn height(&self) -> f64 {
        self.max[1] - self.min[1]
    }

    pub fn area(&self) -> f64 {
        self.width() * self.height()
    }
}

impl<N: NumType> Add<Point<N, 2>> for BoundingBox<N> {
    type Output = Self;

    fn add(self, rhs: Point<N, 2>) -> Self::Output {
        Self {
            min: self.min + rhs,
            max: self.max + rhs,
        }
    }
}

impl<N: NumType> BitOr for BoundingBox<N> {
    type Output = Self;

    fn bitor(self, rhs: Self) -> Self::Output {
        Self {
            min: self.min.element_min(&rhs.min),
            max: self.max.element_max(&rhs.max),
        }
    }
}

impl Mul<f64> for BoundingBox<i64> {
    type Output = Self;

    fn mul(self, rhs: f64) -> Self::Output {
        Self {
            min: self.min * rhs,
            max: self.max * rhs,
        }
    }
}

impl<N: NumType> FromIterator<Point<N, 2>> for Option<BoundingBox<N>> {
    fn from_iter<T: IntoIterator<Item = Point<N, 2>>>(iter: T) -> Self {
        let mut result: Option<BoundingBox<N>> = None;
        for point in iter {
            if let Some(result) = &mut result {
                result.observe(&point);
            } else {
                result = Some(BoundingBox::new(point, point));
            }
        }
        result
    }
}

impl<'a, N: NumType> FromIterator<&'a Point<N, 2>> for Option<BoundingBox<N>> {
    fn from_iter<T: IntoIterator<Item = &'a Point<N, 2>>>(iter: T) -> Self {
        iter.into_iter().copied().collect()
    }
}

impl GridPoint {
    pub fn line_to(&self, other: &Self) -> GridLineIterator {
        GridLineIterator::from_to(self, other)
    }

    pub fn radians_from_to(&self, other: &GridPoint) -> Radians {
        Radians::new(((other[1] - self[1]) as f64).atan2((other[0] - self[0]) as f64))
    }
}

impl FloatPoint {
    pub fn radians_from_to(&self, other: &FloatPoint) -> Radians {
        Radians::new((other[1] - self[1]).atan2(other[0] - self[0]))
    }
}

pub struct GridLineIterator {
    x: i64,
    y: i64,
    dx: i64,
    dy: i64,
    a: i64,
    b: i64,
    diff: i64,
    y_increase: bool,
    x_increase: bool,
}

impl GridLineIterator {
    pub fn from_to(p1: &GridPoint, p2: &GridPoint) -> Self {
        let x_increase = p1[0] < p2[0];
        let y_increase = p1[1] < p2[1];
        let dx = if x_increase {
            p2[0] - p1[0]
        } else {
            p1[0] - p2[0]
        };
        let dy = if y_increase {
            p2[1] - p1[1]
        } else {
            p1[1] - p2[1]
        };
        Self {
            x: p1[0],
            y: p1[1],
            dx,
            dy,
            a: 0,
            b: 0,
            diff: 0,
            x_increase,
            y_increase,
        }
    }

    pub fn pt(&self) -> GridPoint {
        GridPoint::new([
            self.x + if self.x_increase { self.a } else { -self.a },
            self.y + if self.y_increase { self.b } else { -self.b },
        ])
    }

    pub fn starting_at<A: Angle>(start: GridPoint, direction: A, length: i64) -> Self {
        let offset = pt!(
            ceil_magnitude(length as f64 * direction.cos()),
            ceil_magnitude(length as f64 * direction.sin())
        );
        let end = start + offset;
        Self::from_to(&start, &end)
    }
}

fn ceil_magnitude(f: f64) -> i64 {
    let v = if f < 0.0 { -f.abs().ceil() } else { f.ceil() };
    v as i64
}

impl Iterator for GridLineIterator {
    type Item = GridPoint;

    fn next(&mut self) -> Option<Self::Item> {
        if self.a <= self.dx && self.b <= self.dy {
            let result = self.pt();
            if self.diff < 0 || self.dy == 0 {
                self.a += 1;
                self.diff += self.dy;
            } else {
                self.b += 1;
                self.diff -= self.dx;
            }
            Some(result)
        } else {
            None
        }
    }
}

pub fn assert_valid_line_render(p1: &GridPoint, p2: &GridPoint) {
    let points = GridLineIterator::from_to(p1, p2).collect::<Vec<_>>();
    assert_eq!(points[0], *p1);
    assert_eq!(points[points.len() - 1], *p2);
    for i in 1..points.len() {
        if points[i - 1][0] == points[i][0] {
            assert!(points[i - 1][1] == points[i][1] + 1 || points[i - 1][1] == points[i][1] - 1);
        } else {
            assert!(points[i - 1][0] == points[i][0] + 1 || points[i - 1][0] == points[i][0] - 1);
        }
    }
}

pub struct GridOutlineIterator {
    min_x: i64,
    min_y: i64,
    max_x: i64,
    max_y: i64,
    start: GridPoint,
    current: Option<GridPoint>,
    state: GoiState,
}

impl GridOutlineIterator {
    pub fn new(center: GridPoint, size: i64) -> Self {
        if size > 0 {
            let start = center - pt!(size / 2, size / 2);
            let min_x = start[0];
            let min_y = start[1];
            let max_x = min_x + size - 1;
            let max_y = min_y + size - 1;
            let state = if size == 1 {
                GoiState::MinusY
            } else {
                GoiState::PlusX
            };
            Self {
                min_x,
                min_y,
                max_x,
                max_y,
                start,
                current: Some(start),
                state,
            }
        } else {
            Self {
                min_x: 0,
                min_y: 0,
                max_x: 0,
                max_y: 0,
                start: pt!(0, 0),
                current: None,
                state: GoiState::Done,
            }
        }
    }
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
enum GoiState {
    PlusX,
    PlusY,
    MinusX,
    MinusY,
    Done,
}

impl GoiState {
    fn next(&self) -> Self {
        match self {
            Self::PlusX => Self::PlusY,
            Self::PlusY => Self::MinusX,
            Self::MinusX => Self::MinusY,
            _ => Self::Done,
        }
    }

    fn goal(&self, iter: &GridOutlineIterator) -> Option<GridPoint> {
        match self {
            Self::Done => None,
            Self::PlusX => Some(pt!(iter.max_x, iter.min_y)),
            Self::PlusY => Some(pt!(iter.max_x, iter.max_y)),
            Self::MinusX => Some(pt!(iter.min_x, iter.max_y)),
            Self::MinusY => Some(pt!(iter.min_x, iter.min_y)),
        }
    }

    fn update(&self, p: &GridPoint, goal: &GridPoint) -> (Self, Option<GridPoint>) {
        let new_state = if p == goal { self.next() } else { *self };
        match new_state {
            Self::Done => (Self::Done, None),
            Self::PlusX => (new_state, Some(pt!(p[0] + 1, p[1]))),
            Self::PlusY => (new_state, Some(pt!(p[0], p[1] + 1))),
            Self::MinusX => (new_state, Some(pt!(p[0] - 1, p[1]))),
            Self::MinusY => (new_state, Some(pt!(p[0], p[1] - 1))),
        }
    }
}

impl Iterator for GridOutlineIterator {
    type Item = GridPoint;

    fn next(&mut self) -> Option<Self::Item> {
        let result = self.current;
        if let Some(current) = self.current {
            if let Some(goal) = self.state.goal(self) {
                let (state, updated) = self.state.update(&current, &goal);
                if let Some(update) = updated
                    && update == self.start
                {
                    self.state = GoiState::Done;
                    self.current = None;
                } else {
                    self.state = state;
                    self.current = updated;
                }
            }
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use assert_float_eq::assert_float_absolute_eq;
    use rand::RngExt;

    use crate::{
        angle::{Angle, Degrees, Radians},
        bit_grid::ColumnMajorCoordIter,
        point::{
            BoundingBox, GridLineIterator, GridOutlineIterator, Point, assert_valid_line_render,
            ceil_magnitude,
        },
        pt,
    };

    use super::GridPoint;

    #[test]
    fn test_neighbor() {
        test_neighbor_help(GridPoint::new([3, 2]), &[(2, 2), (4, 2), (3, 1), (3, 3)]);
        test_neighbor_help(GridPoint::new([0, 0]), &[(-1, 0), (1, 0), (0, -1), (0, 1)]);
    }

    fn test_neighbor_help(gp: GridPoint, expected: &[(i64, i64)]) {
        let neighbors = gp.manhattan_neighbors().collect::<HashSet<_>>();
        for (x, y) in expected.iter() {
            let np = GridPoint::new([*x, *y]);
            assert!(neighbors.contains(&np));
        }
        assert_eq!(neighbors.len(), expected.len());
    }

    #[test]
    fn test_parse() {
        for (x, y) in [(1, 2), (3, 4), (5, 6)] {
            let text = format!("({x}, {y})");
            let gp = text.parse::<GridPoint>().unwrap();
            assert_eq!(gp[0], x);
            assert_eq!(gp[1], y);
        }
    }

    #[test]
    fn test_from() {
        for n in [0, 1, 2, 3] {
            let point: Point<i64, 2> = n.into();
            point.iter().for_each(|v| assert_eq!(v, n));
        }
    }

    #[test]
    fn test_point_range() {
        let start: Point<i64, 2> = Point::new([-1, -2]);
        let end = Point::new([1, 2]);
        let expected = [
            (-1, -2),
            (0, -2),
            (1, -2),
            (-1, -1),
            (0, -1),
            (1, -1),
            (-1, 0),
            (0, 0),
            (1, 0),
            (-1, 1),
            (0, 1),
            (1, 1),
            (-1, 2),
            (0, 2),
            (1, 2),
        ];
        assert!(
            expected
                .iter()
                .zip(start.point_iter(&end))
                .all(|((ex, ey), p)| *ex == p[0] && *ey == p[1])
        );
    }

    #[test]
    fn test_element_min_max() {
        let a = GridPoint::new([2, 7]);
        let b = GridPoint::new([4, 3]);
        assert_eq!(GridPoint::new([2, 3]), a.element_min(&b));
        assert_eq!(GridPoint::new([4, 7]), a.element_max(&b));
    }

    #[test]
    fn test_singular() {
        let bb: BoundingBox<i64> = BoundingBox::default();
        assert!(bb.singular());
    }

    #[test]
    fn test_bounding_box() {
        let bb: Option<BoundingBox<i64>> =
            [pt!(1, 2), pt!(-3, -2), pt!(-1, -1), pt!(-5, -1), pt!(0, 4)]
                .iter()
                .copied()
                .collect();
        let bb = bb.unwrap();
        assert_eq!(bb.min()[0], -5);
        assert_eq!(bb.max()[0], 1);
        assert_eq!(bb.min()[1], -2);
        assert_eq!(bb.max()[1], 4);
        assert_eq!(bb.center(), pt!(-2, 1));

        let moved = bb + pt!(-1, 1);
        assert_eq!(moved.min()[0], -6);
        assert_eq!(moved.max()[0], 0);
        assert_eq!(moved.min()[1], -1);
        assert_eq!(moved.max()[1], 5);
        assert_eq!(moved.center(), pt!(-3, 2));

        for (p, inside) in [
            (pt!(0, 0), true),
            (pt!(1, -1), false),
            (pt!(2, 2), false),
            (pt!(-6, -1), true),
            (pt!(-6, 5), true),
            (pt!(0, -1), true),
            (pt!(0, 5), true),
            (pt!(-7, -1), false),
            (pt!(0, 6), false),
        ]
        .iter()
        {
            assert_eq!(moved.in_bounds(p), *inside);
        }
    }

    #[test]
    fn test_bounding_box_observe() {
        let mut bb = BoundingBox {
            min: Point { coords: [-2, -1] },
            max: Point { coords: [-2, -1] },
        };
        bb.observe(&pt!(-1, -1));
        let expected = BoundingBox {
            min: Point { coords: [-2, -1] },
            max: Point { coords: [-1, -1] },
        };
        assert_eq!(expected, bb);
    }

    #[test]
    fn test_bounding_box_collect() {
        let bb: Option<BoundingBox<i64>> = [pt!(-2, -1)].iter().copied().collect();
        let bb = bb.unwrap();
        let expected = BoundingBox {
            min: Point { coords: [-2, -1] },
            max: Point { coords: [-2, -1] },
        };
        assert_eq!(bb, expected);
    }

    #[test]
    fn test_ordering() {
        let cds = ColumnMajorCoordIter {
            max_x: 3,
            min_y: 1,
            max_y: 3,
            x: 1,
            y: 1,
        }
        .collect::<Vec<_>>();
        let mut pts = cds.clone();
        pts.sort();
        assert_eq!(cds, pts);
    }

    #[test]
    fn test_grid_line_systematic() {
        let start = GridPoint::new([10, 10]);
        for incline in (0..360).step_by(30) {
            let incline = Degrees::new(incline as f64);
            let offset =
                GridPoint::new([(15.0 * incline.cos()) as i64, (15.0 * incline.sin()) as i64]);
            let end = start + offset;
            assert_valid_line_render(&start, &end);
        }
    }

    #[test]
    fn test_grid_line_randomized() {
        let mut rnd = rand::rng();
        for _ in 0..100 {
            let p1 = GridPoint::new([rnd.random_range(-100..=100), rnd.random_range(-100..=100)]);
            let p2 = GridPoint::new([rnd.random_range(-100..=100), rnd.random_range(-100..=100)]);
            assert_valid_line_render(&p1, &p2);
        }
    }

    #[test]
    fn test_ceil_magnitude() {
        for (p, x) in [(2.4, 3), (5.6, 6), (6.8, 7), (100.1, 101)] {
            assert_eq!(ceil_magnitude(p), x);
            assert_eq!(ceil_magnitude(-p), -x);
        }
    }

    #[test]
    fn test_heading_offset() {
        let pairs = [
            (pt!(1, 2), pt!(3, 4), 0.7853981633974483),
            (pt!(3, 4), pt!(1, 2), -2.356194490192345),
            (pt!(3, 2), pt!(1, 4), 2.356194490192345),
            (pt!(1, 4), pt!(3, 2), -0.7853981633974483),
        ];
        for (a, b, r) in pairs.iter() {
            assert_float_absolute_eq!(a.radians_from_to(b).as_f64(), *r, 0.000001);
        }
    }

    #[test]
    fn test_grid_starting_direction() {
        let start = pt!(0, 0);
        for heading in (0..360).step_by(30) {
            let length = 100;
            let heading = Degrees::new(heading as f64);
            let (last_heading, last_length) = last_heading_length(start, heading, length);
            assert_float_absolute_eq!(heading.radians().as_f64(), last_heading.as_f64(), 0.01);
            assert_float_absolute_eq!(length as f64, last_length, 1.0);

            for offset in (90..360).step_by(90) {
                let alt_heading = heading + Degrees::new(offset as f64);
                let (_, alt_last_length) = last_heading_length(start, alt_heading, length);
                assert_float_absolute_eq!(alt_last_length, last_length, 1.0);
            }
        }
    }

    fn last_heading_length(start: GridPoint, heading: Degrees, length: i64) -> (Radians, f64) {
        let points = GridLineIterator::starting_at(start, heading, length).collect::<Vec<_>>();
        let last = points.last().unwrap();
        let last_heading = Radians::from(pt!(last[0] as f64, last[1] as f64));
        let last_length = ((last[0].pow(2) + last[1].pow(2)) as f64).sqrt();
        (last_heading, last_length)
    }

    #[test]
    fn test_grid_outline_iterator_0() {
        let points = GridOutlineIterator::new(pt!(0, 0), 0).collect::<Vec<_>>();
        assert_eq!(points.len(), 0);
    }

    #[test]
    fn test_grid_outline_iterator_1() {
        let center = pt!(1, 2);
        let size = 1;
        let points = GridOutlineIterator::new(center, size).collect::<Vec<_>>();
        assert_eq!(points.len(), 1);
        assert_eq!(points[0], center);
    }

    #[test]
    fn test_grid_outline_iterator_2() {
        let center = pt!(-3, -1);
        let size = 2;
        let points = GridOutlineIterator::new(center, size).collect::<Vec<_>>();
        assert_eq!(points.len(), 4);
        assert_eq!(
            points,
            vec![pt!(-4, -2), pt!(-3, -2), pt!(-3, -1), pt!(-4, -1)]
        );
    }

    #[test]
    fn test_grid_outline_iterator_2b() {
        let center = pt!(3, 1);
        let size = 2;
        let points = GridOutlineIterator::new(center, size).collect::<Vec<_>>();
        assert_eq!(points.len(), 4);
        assert_eq!(points, vec![pt!(2, 0), pt!(3, 0), pt!(3, 1), pt!(2, 1)]);
    }

    #[test]
    fn test_grid_outline_iterator_3() {
        let center = pt!(-3, 5);
        let points = GridOutlineIterator::new(center, 3).collect::<Vec<_>>();
        assert_eq!(points.len(), 8);
        assert_eq!(
            points,
            vec![
                pt!(-4, 4),
                pt!(-3, 4),
                pt!(-2, 4),
                pt!(-2, 5),
                pt!(-2, 6),
                pt!(-3, 6),
                pt!(-4, 6),
                pt!(-4, 5)
            ]
        );
    }

    #[test]
    fn test_grid_outline_iterator_4() {
        let center = pt!(3, 4);
        let points = GridOutlineIterator::new(center, 4).collect::<Vec<_>>();
        assert_eq!(points.len(), 12);
        assert_eq!(
            points,
            vec![
                pt!(1, 2),
                pt!(2, 2),
                pt!(3, 2),
                pt!(4, 2),
                pt!(4, 3),
                pt!(4, 4),
                pt!(4, 5),
                pt!(3, 5),
                pt!(2, 5),
                pt!(1, 5),
                pt!(1, 4),
                pt!(1, 3),
            ]
        );
    }
}
