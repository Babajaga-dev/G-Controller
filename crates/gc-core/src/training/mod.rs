//! L'addestramento nel simulatore, la parte pura (senza interfaccia): il mondo
//! artificiale in cui vola il drone finto, gli urti, gli esercizi con il loro
//! giudizio e le telecamere. Il mondo esiste solo nel simulatore: nessun dato di
//! questo modulo arriva da un collegamento vero, e nessun ostacolo, porta o
//! confine si disegna sulla mappa di una scheda vera.
//!
//! Gli assi sono quelli del volo, NED attorno alla piazzola (nord, est, giù),
//! in metri; la quota sopra la terra è `-d`.
//!
//! - [`world`]: i punti ([`P3`]), i solidi ([`Solid`], con le forme [`Shape`] e i
//!   materiali [`Material`] dei pezzi dell'ambiente) e il mondo ([`World`]).
//! - [`environment`]: gli ambienti ([`Environment`]: il «Campo» e il «Giardino»), il
//!   mondo di un esercizio in ciascuno ([`world_in`]) e i modelli 3D che vestono i
//!   pezzi del Giardino ([`garden_dressing`]).
//! - [`collide`]: l'urto lungo il tratto di un passo ([`contact`]) e la soglia
//!   fra atterraggio e schianto ([`is_crash`]).
//! - [`exercise`]: il giudizio di un esercizio sui campioni della telemetria
//!   ([`Exercise`]).
//! - [`route`]: il percorso di un esercizio e la sua prossima meta, come dati
//!   ([`Exercise::route`]).
//! - [`hint`]: che cosa consigliare ai comandi in base alla fase, alla meta del passo e
//!   alla telemetria ([`advise`](hint::advise)).
//! - [`syllabus`]: l'elenco degli esercizi, il mondo e i passi di ciascuno.
//! - [`camera`]: l'occhio della vista ([`eye`](camera::eye)).

pub mod camera;
pub mod collide;
pub mod environment;
pub mod exercise;
pub mod hint;
pub mod route;
pub mod syllabus;
pub mod world;

pub use collide::{contact, contact_timed, is_crash, Contact, CRASH_VZ_MPS};
pub use environment::{garden_dressing, garden_solids, world_in, Environment, GARDEN_HALF_M};
pub use exercise::{Exercise, ExerciseId, Fail, Phase, Result, Sample};
pub use route::{Cross, Goal, Mark, Route};
pub use syllabus::{syllabus, world_for};
pub use world::{Dressing, Material, Model, Shape, Solid, World, AREA_HALF_M, DRONE_RADIUS_M, P3};
