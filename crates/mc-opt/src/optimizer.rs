//! An optimization that runs one design at a time.

use mc_edit::{EditError, Parameter, Sketch};

use crate::problem::{Problem, ProblemError};
use crate::search::{Method, Score, Search};

/// A running or finished optimization.
#[derive(Debug, Clone)]
pub struct Optimizer {
    problem: Problem,
    search: Search,
    history: Vec<(usize, Score)>,
}

impl Optimizer {
    /// Optimization of the study in `sketch`, which rates the drawn design
    /// first. The same seed gives the same result.
    pub fn new(sketch: &Sketch, method: Method, seed: u64) -> Result<Self, ProblemError> {
        let problem = Problem::new(sketch)?;
        let search = Search::new(problem.start(), method, seed);
        Ok(Self {
            problem,
            search,
            history: Vec::new(),
        })
    }

    /// Rates one more design. Returns whether there is more to do.
    pub fn step(&mut self) -> bool {
        let Some(x) = self.search.proposal() else {
            return false;
        };
        let score = self.problem.score(x);
        if self.best().is_none_or(|b| score.is_better(&b)) {
            self.history.push((self.search.rated(), score));
        }
        self.search.rate(score);
        !self.is_finished()
    }

    pub fn is_finished(&self) -> bool {
        self.search.proposal().is_none()
    }

    /// Rated designs, and the most there can be.
    pub fn progress(&self) -> [usize; 2] {
        [self.search.rated(), self.search.limit()]
    }

    /// Score of the best design so far.
    pub fn best(&self) -> Option<Score> {
        self.search.best().map(|(_, score)| score)
    }

    /// Improvements: number of designs rated before, and the new best score.
    pub fn history(&self) -> &[(usize, Score)] {
        &self.history
    }

    /// Dimensions of the best design so far.
    pub fn parameters(&self) -> Vec<(Parameter, f64)> {
        let best = self.search.best();
        best.map_or(Vec::new(), |(x, _)| self.problem.parameters(x))
    }

    /// The best design so far.
    pub fn design(&self) -> Option<Result<Sketch, EditError>> {
        self.search.best().map(|(x, _)| self.problem.design(x))
    }
}
