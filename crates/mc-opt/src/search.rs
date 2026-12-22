//! Search for the best point of the unit cube.
//!
//! Every method compares scores only, so no weights are needed to combine
//! broken limits with the value of the goal.

use std::cmp::Ordering;

/// How good a design is; compared field by field, smaller is better.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Score {
    /// Share of the motion that cannot be computed; above 1 when the design
    /// cannot even be built.
    pub missing: f64,
    /// Sum of the largest excess over every limit.
    pub excess: f64,
    /// Value of the goal.
    pub value: f64,
}

impl Score {
    /// Score of a design that fulfils all limits.
    pub fn of(value: f64) -> Self {
        Self {
            missing: 0.0,
            excess: 0.0,
            value,
        }
    }

    /// Whether the whole motion works and no limit is broken.
    pub fn is_valid(&self) -> bool {
        self.missing == 0.0 && self.excess == 0.0 && self.value.is_finite()
    }

    pub fn is_better(&self, other: &Self) -> bool {
        self.order(other) == Ordering::Less
    }

    fn order(&self, other: &Self) -> Ordering {
        // An undefined value is worse than any other.
        let order = |a: f64, b: f64| match (a.is_nan(), b.is_nan()) {
            (false, false) => a.total_cmp(&b),
            (a, b) => a.cmp(&b),
        };
        order(self.missing, other.missing)
            .then(order(self.excess, other.excess))
            .then(order(self.value, other.value))
    }
}

/// Which stages a search has.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Method {
    /// Random designs, evolution of the best ones, then refinement.
    #[default]
    Global,
    /// Refinement of the first design only.
    Local,
    /// Random designs only.
    Random,
}

/// A design and its score.
type Rated = (Vec<f64>, Score);

/// Mutation factors are drawn from this range (differential evolution).
const MUTATION: [f64; 2] = [0.4, 0.9];
/// Share of the coordinates taken from the mutant.
const CROSSOVER: f64 = 0.9;
/// Size of the first simplex of the refinement.
const SIMPLEX: f64 = 0.05;
/// Extent below which a population or simplex has converged.
const CONVERGED: f64 = 1e-9;

#[derive(Debug, Clone)]
enum Stage {
    /// Random designs, collected for the evolution.
    Sample {
        rated: Vec<Rated>,
    },
    /// Differential evolution; `next` is the member to be challenged.
    Evolve {
        population: Vec<Rated>,
        next: usize,
        generation: usize,
    },
    Refine {
        simplex: Vec<Rated>,
        step: Refine,
        /// Best score when this simplex was built.
        since: Score,
    },
    Done,
}

/// What the proposed point of a Nelder-Mead step is.
#[derive(Debug, Clone)]
enum Refine {
    /// Another corner of the first simplex.
    Corner,
    Reflected,
    /// Twice as far as the reflected point.
    Expanded(Rated),
    /// Between the centre and the worst corner or the reflected point, which
    /// has the given score.
    Contracted(Score),
    /// Corner `i` moved towards the best one.
    Shrunk(usize),
}

/// A search that proposes one point at a time: rate [`Search::proposal`] and
/// pass the score to [`Search::rate`]. The same seed gives the same search.
#[derive(Debug, Clone)]
pub struct Search {
    method: Method,
    dimensions: usize,
    random: Random,
    stage: Stage,
    proposal: Vec<f64>,
    best: Option<Rated>,
    rated: usize,
    refined: usize,
}

impl Search {
    /// Search that rates `start` first. Coordinates range from 0 to 1.
    pub fn new(start: Vec<f64>, method: Method, seed: u64) -> Self {
        Self {
            method,
            dimensions: start.len(),
            random: Random(seed),
            stage: Stage::Sample { rated: Vec::new() },
            proposal: start,
            best: None,
            rated: 0,
            refined: 0,
        }
    }

    /// The next point to rate; `None` when the search is over.
    pub fn proposal(&self) -> Option<&[f64]> {
        (!matches!(self.stage, Stage::Done)).then_some(&self.proposal)
    }

    /// The best point so far.
    pub fn best(&self) -> Option<(&[f64], Score)> {
        self.best.as_ref().map(|(x, s)| (x.as_slice(), *s))
    }

    /// Number of rated points.
    pub fn rated(&self) -> usize {
        self.rated
    }

    /// Most points this search can rate.
    pub fn limit(&self) -> usize {
        self.samples() + self.generations() * self.population() + self.refinements()
    }

    fn samples(&self) -> usize {
        match self.method {
            Method::Global => 4 * self.population(),
            Method::Local => 1,
            Method::Random => 100 * (self.dimensions + 1),
        }
    }

    fn population(&self) -> usize {
        (10 * self.dimensions).clamp(20, 100)
    }

    fn generations(&self) -> usize {
        match self.method {
            Method::Global => 150,
            Method::Local | Method::Random => 0,
        }
    }

    fn refinements(&self) -> usize {
        match self.method {
            Method::Global | Method::Local => 400 * (self.dimensions + 1),
            Method::Random => 0,
        }
    }

    /// Score of the last proposal; prepares the next one.
    pub fn rate(&mut self, score: Score) {
        if matches!(self.stage, Stage::Done) {
            return;
        }
        self.rated += 1;
        let rated = (std::mem::take(&mut self.proposal), score);
        if self.best.as_ref().is_none_or(|b| score.is_better(&b.1)) {
            self.best = Some(rated.clone());
        }
        let stage = std::mem::replace(&mut self.stage, Stage::Done);
        self.stage = match stage {
            Stage::Sample { rated: list } => self.sampled(list, rated),
            Stage::Evolve {
                population,
                next,
                generation,
            } => self.evolved(population, next, generation, rated),
            Stage::Refine {
                simplex,
                step,
                since,
            } => self.refined(simplex, step, since, rated),
            Stage::Done => Stage::Done,
        };
    }

    // --- random sampling ----------------------------------------------------------

    fn sampled(&mut self, mut list: Vec<Rated>, rated: Rated) -> Stage {
        list.push(rated);
        if list.len() < self.samples() {
            self.proposal = (0..self.dimensions).map(|_| self.random.unit()).collect();
            return Stage::Sample { rated: list };
        }
        if self.generations() == 0 {
            return self.start_refining(SIMPLEX);
        }
        list.sort_by(|a, b| a.1.order(&b.1));
        list.truncate(self.population());
        self.challenge(list, 0, 0)
    }

    // --- differential evolution -----------------------------------------------------

    /// Proposes a rival of member `next`: a random member moved by the
    /// difference of two others, crossed with `next`.
    fn challenge(&mut self, population: Vec<Rated>, next: usize, generation: usize) -> Stage {
        let picks: [usize; 3] = {
            let mut found = [next; 3];
            for i in 0..3 {
                while found[i] == next || found[..i].contains(&found[i]) {
                    found[i] = self.random.below(population.len());
                }
            }
            found
        };
        let [a, b, c] = picks.map(|i| &population[i].0);
        let factor = MUTATION[0] + (MUTATION[1] - MUTATION[0]) * self.random.unit();
        let always = self.random.below(self.dimensions);
        let own = &population[next].0;
        self.proposal = (0..self.dimensions)
            .map(|k| {
                if k == always || self.random.unit() < CROSSOVER {
                    // Back halfway from outside, so that the edges can be reached
                    // but do not collect the population.
                    let v = a[k] + factor * (b[k] - c[k]);
                    match v {
                        v if v < 0.0 => 0.5 * a[k],
                        v if v > 1.0 => 0.5 * (a[k] + 1.0),
                        v => v,
                    }
                } else {
                    own[k]
                }
            })
            .collect();
        Stage::Evolve {
            population,
            next,
            generation,
        }
    }

    fn evolved(
        &mut self,
        mut population: Vec<Rated>,
        next: usize,
        generation: usize,
        rival: Rated,
    ) -> Stage {
        if !population[next].1.is_better(&rival.1) {
            population[next] = rival;
        }
        if next + 1 < population.len() {
            return self.challenge(population, next + 1, generation);
        }
        let extent = extent(&population);
        if generation + 1 < self.generations() && extent > CONVERGED.sqrt() {
            return self.challenge(population, 0, generation + 1);
        }
        self.start_refining(extent.clamp(1e-3, SIMPLEX))
    }

    // --- Nelder-Mead ----------------------------------------------------------------

    /// Builds a simplex of size `size` around the best point.
    fn start_refining(&mut self, size: f64) -> Stage {
        let Some(best) = self.best.clone() else {
            return Stage::Done;
        };
        if self.refined >= self.refinements() || self.dimensions == 0 {
            return Stage::Done;
        }
        let since = best.1;
        self.corner(vec![best], size, since)
    }

    fn corner(&mut self, simplex: Vec<Rated>, size: f64, since: Score) -> Stage {
        let k = simplex.len() - 1;
        let mut x = simplex[0].0.clone();
        x[k] += if x[k] + size <= 1.0 { size } else { -size };
        self.proposal = x;
        Stage::Refine {
            simplex,
            step: Refine::Corner,
            since,
        }
    }

    fn refined(
        &mut self,
        mut simplex: Vec<Rated>,
        step: Refine,
        since: Score,
        new: Rated,
    ) -> Stage {
        self.refined += 1;
        let worst = simplex.len() - 1;
        match step {
            Refine::Corner => {
                // The corners differ from the first one by the same size.
                let size = extent(&[simplex[0].clone(), new.clone()]);
                simplex.push(new);
                if simplex.len() <= self.dimensions {
                    return self.corner(simplex, size, since);
                }
            }
            Refine::Reflected => {
                if new.1.is_better(&simplex[0].1) {
                    self.proposal = self.along(&simplex, 2.0);
                    return Stage::Refine {
                        simplex,
                        step: Refine::Expanded(new),
                        since,
                    };
                }
                if new.1.is_better(&simplex[worst - 1].1) {
                    simplex[worst] = new;
                } else {
                    let outside = new.1.is_better(&simplex[worst].1);
                    self.proposal = self.along(&simplex, if outside { 0.5 } else { -0.5 });
                    let score = if outside { new.1 } else { simplex[worst].1 };
                    return Stage::Refine {
                        simplex,
                        step: Refine::Contracted(score),
                        since,
                    };
                }
            }
            Refine::Expanded(reflected) => {
                simplex[worst] = if new.1.is_better(&reflected.1) {
                    new
                } else {
                    reflected
                };
            }
            Refine::Contracted(score) => {
                if !new.1.is_better(&score) {
                    return self.shrink(simplex, 1, since);
                }
                simplex[worst] = new;
            }
            Refine::Shrunk(i) => {
                simplex[i] = new;
                if i < worst {
                    return self.shrink(simplex, i + 1, since);
                }
            }
        }
        self.reflect(simplex, since)
    }

    /// Next step from a complete simplex.
    fn reflect(&mut self, mut simplex: Vec<Rated>, since: Score) -> Stage {
        simplex.sort_by(|a, b| a.1.order(&b.1));
        if extent(&simplex) < CONVERGED {
            // A simplex can collapse before the minimum, so try again from
            // there as long as that helps.
            return if simplex[0].1.is_better(&since) {
                self.start_refining(0.2 * SIMPLEX)
            } else {
                Stage::Done
            };
        }
        if self.refined >= self.refinements() {
            return Stage::Done;
        }
        self.proposal = self.along(&simplex, 1.0);
        Stage::Refine {
            simplex,
            step: Refine::Reflected,
            since,
        }
    }

    /// Point on the line from the worst corner through the centre of the
    /// others, `factor` times their distance beyond the centre.
    fn along(&self, simplex: &[Rated], factor: f64) -> Vec<f64> {
        let (worst, others) = (&simplex[simplex.len() - 1].0, &simplex[..simplex.len() - 1]);
        let count = others.len() as f64;
        (0..self.dimensions)
            .map(|k| {
                let centre = others.iter().map(|(x, _)| x[k]).sum::<f64>() / count;
                (centre + factor * (centre - worst[k])).clamp(0.0, 1.0)
            })
            .collect()
    }

    fn shrink(&mut self, simplex: Vec<Rated>, i: usize, since: Score) -> Stage {
        let pairs = simplex[0].0.iter().zip(&simplex[i].0);
        self.proposal = pairs.map(|(best, x)| 0.5 * (best + x)).collect();
        Stage::Refine {
            simplex,
            step: Refine::Shrunk(i),
            since,
        }
    }
}

/// Largest distance along an axis between a point and the first one.
fn extent(points: &[Rated]) -> f64 {
    let distances = points.iter().flat_map(|(x, _)| {
        let pairs = x.iter().zip(&points[0].0);
        pairs.map(|(a, b)| (a - b).abs())
    });
    distances.fold(0.0, f64::max)
}

/// SplitMix64: small, fast and the same on every platform.
#[derive(Debug, Clone)]
struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Number from 0 to below 1.
    fn unit(&mut self) -> f64 {
        const SCALE: f64 = 1.0 / (1u64 << 53) as f64;
        (self.next() >> 11) as f64 * SCALE
    }

    /// Index below `n`, which must not be zero.
    fn below(&mut self, n: usize) -> usize {
        // The bias is far below what matters for a few hundred values.
        (self.next() % n as u64) as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(start: Vec<f64>, method: Method, f: impl Fn(&[f64]) -> Score) -> Search {
        let mut search = Search::new(start, method, 7);
        while let Some(x) = search.proposal() {
            assert!(x.iter().all(|v| (0.0..=1.0).contains(v)), "{x:?}");
            let score = f(x);
            search.rate(score);
            assert!(search.rated() <= search.limit() + 10, "ends");
        }
        search
    }

    fn assert_best(search: &Search, expected: &[f64], tolerance: f64) {
        let (x, _) = search.best().unwrap();
        for (a, b) in x.iter().zip(expected) {
            assert!((a - b).abs() < tolerance, "{x:?}");
        }
    }

    fn sphere(x: &[f64]) -> Score {
        Score::of(x.iter().map(|v| (v - 0.3).powi(2)).sum())
    }

    #[test]
    fn refinement_finds_a_smooth_minimum() {
        for n in 1..=5 {
            let search = run(vec![0.9; n], Method::Local, sphere);
            assert_best(&search, &vec![0.3; n], 1e-6);
        }
    }

    #[test]
    fn refinement_follows_a_curved_valley() {
        // Rosenbrock's function with its minimum (1, 1) at (0.75, 0.75).
        let f = |x: &[f64]| {
            let [a, b] = [4.0 * x[0] - 2.0, 4.0 * x[1] - 2.0];
            Score::of((1.0 - a).powi(2) + 100.0 * (b - a * a).powi(2))
        };
        assert_best(&run(vec![0.2, 0.8], Method::Local, f), &[0.75, 0.75], 1e-5);
    }

    #[test]
    fn global_search_leaves_a_local_minimum() {
        // Many dips; the deepest is at 0.3.
        let f = |x: &[f64]| {
            let dips = x.iter().map(|v| {
                let d = 10.0 * (v - 0.3);
                d * d + 10.0 * (1.0 - (std::f64::consts::TAU * d).cos())
            });
            Score::of(dips.sum())
        };
        let local = run(vec![0.9; 3], Method::Local, f);
        assert!(local.best().unwrap().1.value > 1.0, "stays in a dip");
        assert_best(&run(vec![0.9; 3], Method::Global, f), &[0.3; 3], 1e-6);
    }

    #[test]
    fn limits_and_edges_are_kept() {
        // As small as possible, but x + y at least 0.5, which cuts off the
        // minimum at the corner.
        let f = |x: &[f64]| Score {
            missing: 0.0,
            excess: (0.5 - x[0] - x[1]).max(0.0),
            value: x[0] + 2.0 * x[1],
        };
        let search = run(vec![0.9, 0.9], Method::Global, f);
        assert!(search.best().unwrap().1.is_valid());
        assert_best(&search, &[0.5, 0.0], 1e-3);
    }

    #[test]
    fn random_search_only_samples_and_starts_with_the_given_point() {
        let search = run(vec![0.3, 0.3], Method::Random, sphere);
        assert_eq!(search.best().unwrap().0, [0.3, 0.3]);
        assert_eq!(search.rated(), search.limit());
    }

    #[test]
    fn scores_are_ordered_by_what_matters_most() {
        let score = |missing, excess, value| Score {
            missing,
            excess,
            value,
        };
        let ordered = [
            score(0.0, 0.0, 1.0),
            score(0.0, 0.0, 2.0),
            score(0.0, 0.0, f64::NAN),
            score(0.0, 0.1, 0.0),
            score(0.5, 0.0, 0.0),
            score(2.0, 0.0, 0.0),
        ];
        for pair in ordered.windows(2) {
            assert!(pair[0].is_better(&pair[1]) && !pair[1].is_better(&pair[0]));
        }
        assert!(!score(0.0, 0.0, f64::NAN).is_valid());
    }

    #[test]
    fn the_same_seed_repeats_the_search() {
        let runs = [0, 1].map(|_| run(vec![0.5; 2], Method::Global, sphere));
        assert_eq!(runs[0].best(), runs[1].best());
        assert_eq!(runs[0].rated(), runs[1].rated());
    }
}
