//! Supervisory runtime of ResilientBot-Core.
//!
//! The runtime owns the clock of an experiment. In every control tick it asks the simulation for an observation,
//! damages it as the scenario demands, hands it to the control engine, checks the answer and decides about recovery.

pub mod bench;
pub mod child;
pub mod faults;
pub mod protocol;
pub mod rng;
pub mod scenario;
pub mod supervisor;
pub mod trial;
