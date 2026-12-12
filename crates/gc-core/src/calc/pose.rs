//! Pose degli accelerometri: monitor della posa, temperatura e trim.
//!
//! Il firmware non controlla mai la posa: una posa storta o un movimento
//! finiscono negli offset e nelle scale. Qui si verifica dal vivo, su tutte e
//! due le IMU, che il drone sia nella posa richiesta, fermo e lontano dalle
//! pose già confermate, prima di ogni conferma.

use std::collections::VecDeque;
use std::f32::consts::{FRAC_PI_2, PI};
use std::time::Duration;

use super::{angle_deg, norm, sub, V3};

/// Le sei pose della calibrazione, con il valore di
/// `MAV_CMD_ACCELCAL_VEHICLE_POS.param1`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccelPose {
    Level = 1,
    LeftDown = 2,
    RightDown = 3,
    NoseDown = 4,
    NoseUp = 5,
    Back = 6,
}

impl AccelPose {
    pub const ALL: [AccelPose; 6] = [
        AccelPose::Level,
        AccelPose::LeftDown,
        AccelPose::RightDown,
        AccelPose::NoseDown,
        AccelPose::NoseUp,
        AccelPose::Back,
    ];

    /// La posa richiesta dalla scheda; `None` per ogni altro valore, compresi
    /// 16777215 (riuscita), 16777216 (fallita), i non interi e NaN.
    pub fn from_param(p: f32) -> Option<AccelPose> {
        Self::ALL.into_iter().find(|pose| pose.param() == p)
    }

    /// Il `param1` di questa posa.
    pub fn param(self) -> f32 {
        f32::from(self as u8)
    }

    /// La gravità attesa (X avanti, Y destra, Z giù) in mG, come la misura un
    /// accelerometro fermo nella posa.
    pub fn expected_mg(self) -> V3 {
        match self {
            AccelPose::Level => [0.0, 0.0, -1000.0],
            AccelPose::LeftDown => [0.0, 1000.0, 0.0],
            AccelPose::RightDown => [0.0, -1000.0, 0.0],
            AccelPose::NoseDown => [-1000.0, 0.0, 0.0],
            AccelPose::NoseUp => [1000.0, 0.0, 0.0],
            AccelPose::Back => [0.0, 0.0, 1000.0],
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            AccelPose::Level => "In piano",
            AccelPose::LeftDown => "Fianco sinistro giù",
            AccelPose::RightDown => "Fianco destro giù",
            AccelPose::NoseDown => "Muso giù",
            AccelPose::NoseUp => "Muso su",
            AccelPose::Back => "A pancia in su",
        }
    }

    pub fn instruction(self) -> &'static str {
        match self {
            AccelPose::Level => "Appoggia il drone in piano, sulle zampe, e non toccarlo",
            AccelPose::LeftDown => {
                "Appoggia il drone sul fianco sinistro, contro un supporto, e non toccarlo"
            }
            AccelPose::RightDown => {
                "Appoggia il drone sul fianco destro, contro un supporto, e non toccarlo"
            }
            AccelPose::NoseDown => "Appoggia il drone sul muso, contro un muro, e non toccarlo",
            AccelPose::NoseUp => {
                "Appoggia il drone sulla coda, muso in alto, contro un muro, e non toccarlo"
            }
            AccelPose::Back => "Capovolgi il drone a pancia in su e non toccarlo",
        }
    }

    /// Rollio e beccheggio del drone nella posa, in radianti: quelli che
    /// `attitude_from_gravity` dà per `expected_mg` (a pancia in su il
    /// rollio è π).
    pub fn attitude_rad(self) -> (f32, f32) {
        match self {
            AccelPose::Level => (0.0, 0.0),
            AccelPose::LeftDown => (-FRAC_PI_2, 0.0),
            AccelPose::RightDown => (FRAC_PI_2, 0.0),
            AccelPose::NoseDown => (0.0, -FRAC_PI_2),
            AccelPose::NoseUp => (0.0, FRAC_PI_2),
            AccelPose::Back => (PI, 0.0),
        }
    }

    /// Vero per le pose che si appoggiano a un supporto o a un muro (2-5).
    pub fn support(self) -> bool {
        matches!(
            self,
            AccelPose::LeftDown | AccelPose::RightDown | AccelPose::NoseDown | AccelPose::NoseUp
        )
    }
}

/// Tempo di permanenza della posa, in ms (spec, costante di PX4).
const HOLD_MS: u64 = 1300;

/// Tempo di permanenza della posa prima della conferma (spec, costante di
/// PX4). È anche la finestra della dispersione.
pub const HOLD: Duration = Duration::from_millis(HOLD_MS);

/// Le soglie dei controlli della posa. Sono tutte tolleranze della procedura,
/// da tarare al banco.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tolerances {
    /// Angolo massimo dalla posa attesa, pose 2-6, in gradi.
    pub pose_deg: f64,
    /// Angolo massimo dalla posa attesa in piano, in gradi.
    pub level_deg: f64,
    /// Distanza dalla media sotto cui un campione è fermo, in mG.
    pub still_mg: f64,
    /// Norma del giroscopio sotto cui un campione è fermo, in rad/s.
    pub gyro_rad_s: f64,
    /// Angolo minimo dalle pose già confermate, in gradi.
    pub separation_deg: f64,
    /// Angolo fra le due IMU oltre cui si segnala il disaccordo, in gradi.
    pub disagreement_deg: f64,
    /// Distanza massima fra due campioni consecutivi della stessa IMU, e fra
    /// gli ultimi campioni delle due IMU, in ms. La serie si spezza sempre ai
    /// 500 ms di `PROCEDURE` (vedi `PoseMonitor::push`); il verdetto
    /// ricontrolla con questo valore i buchi negli ultimi 1300 ms di ogni
    /// serie e la distanza fra le due IMU.
    pub max_gap_ms: u64,
}

/// Tolleranze della procedura: 15° dalla posa (il wiki ArduPilot ammette circa
/// 20°), 5° in piano (oltre 10° il firmware scarta il trim senza dirlo),
/// 25 mG e 0,1 rad/s di immobilità (costanti di PX4), 60° di separazione (il
/// firmware vuole 45°), disaccordo segnalato oltre 10°, al massimo 500 ms fra
/// due campioni (le IMU arrivano a 25 Hz, cioè ogni 40 ms).
pub const PROCEDURE: Tolerances = Tolerances {
    pose_deg: 15.0,
    level_deg: 5.0,
    still_mg: 25.0,
    gyro_rad_s: 0.1,
    separation_deg: 60.0,
    disagreement_deg: 10.0,
    max_gap_ms: 500,
};

/// L'angolo massimo dalla posa attesa per `pose`, in gradi: `level_deg` in
/// piano, `pose_deg` nelle altre. Lo usano il verdetto e la guida della posa
/// (`calc::pose_guide`): una sola soglia per la conferma e per «In posizione».
pub fn limit_deg(pose: AccelPose, tol: &Tolerances) -> f64 {
    if pose == AccelPose::Level {
        tol.level_deg
    } else {
        tol.pose_deg
    }
}

/// Un campione di un'IMU: tempo della scheda, accelerazione grezza in mG,
/// velocità angolare in rad/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub at_ms: u64,
    pub acc_mg: V3,
    pub gyro_rad_s: V3,
}

/// I controlli di un'IMU. Senza dati ogni valore è `None`, `still_ms` è 0 e
/// gli esiti sono falsi, salvo `separation_ok`, che è vero quando non c'è
/// nessuna posa confermata.
#[derive(Debug, Clone, PartialEq)]
pub struct ImuCheck {
    /// La media della serie in corso, in mG.
    pub mean_mg: Option<V3>,
    /// L'angolo fra la media e la gravità attesa, in gradi.
    pub angle_deg: Option<f64>,
    /// La massima distanza dalla media negli ultimi 1300 ms della serie, in mG.
    pub spread_mg: Option<f64>,
    /// La massima norma del giroscopio negli ultimi 1300 ms della serie.
    pub gyro_rad_s: Option<f64>,
    /// Da quanto dura la serie, in ms.
    pub still_ms: u64,
    /// Il buco più lungo fra due campioni negli ultimi 1300 ms della serie,
    /// in ms.
    pub gap_ms: Option<u64>,
    /// Il minimo angolo dalle pose confermate di questa IMU, in gradi;
    /// `None` se non ce ne sono o se un angolo non si può calcolare.
    pub separation_deg: Option<f64>,
    pub angle_ok: bool,
    /// Ferma da 1300 ms, con dispersione, giroscopio e buco più lungo entro
    /// le soglie.
    pub still_ok: bool,
    /// Lontana abbastanza da ogni posa confermata (vero se non ce ne sono).
    pub separation_ok: bool,
}

/// Il verdetto su una posa, per tutte e due le IMU.
#[derive(Debug, Clone, PartialEq)]
pub struct PoseVerdict {
    pub pose: AccelPose,
    pub imu: [ImuCheck; 2],
    /// L'angolo fra le medie delle due IMU, in gradi.
    pub disagreement_deg: Option<f64>,
    /// Disaccordo oltre la soglia: si segnala ma non blocca.
    pub disagree: bool,
    /// La distanza fra gli ultimi campioni delle due IMU, in ms; `None` se
    /// un'IMU non ha mai mandato niente.
    pub streams_gap_ms: Option<u64>,
    /// I due flussi vanno di pari passo: distanza entro `tol.max_gap_ms`.
    pub streams_ok: bool,
    /// Il piano è stato controllato con la livella (osservazione
    /// dell'operatore); serve solo alla posa in piano.
    pub level_checked: bool,
    /// Avanzamento della permanenza, da 0 a 1.
    pub hold: f32,
    /// La posa si può confermare.
    pub ready: bool,
}

/// Un campione della finestra della dispersione.
#[derive(Debug, Clone, Copy, PartialEq)]
struct WindowSample {
    at_ms: u64,
    acc_mg: V3,
    gyro_norm: f64,
    /// La distanza dal campione precedente della serie (0 per il primo): con
    /// quella del primo campione della finestra si copre la finestra intera.
    gap_ms: u64,
}

/// La serie in corso di un'IMU: campioni consecutivi fermi.
#[derive(Debug, Clone, PartialEq)]
struct Series {
    first_ms: u64,
    last_ms: u64,
    sum: V3,
    count: u64,
    /// I campioni con `at_ms` negli ultimi 1300 ms (estremo sinistro escluso).
    window: VecDeque<WindowSample>,
}

impl Series {
    fn start(s: &ImuSample, gyro_norm: f64) -> Series {
        let mut window = VecDeque::new();
        window.push_back(WindowSample {
            at_ms: s.at_ms,
            acc_mg: s.acc_mg,
            gyro_norm,
            gap_ms: 0,
        });
        Series {
            first_ms: s.at_ms,
            last_ms: s.at_ms,
            sum: s.acc_mg,
            count: 1,
            window,
        }
    }

    fn mean(&self) -> V3 {
        let n = self.count as f64;
        [self.sum[0] / n, self.sum[1] / n, self.sum[2] / n]
    }

    fn add(&mut self, s: &ImuSample, gyro_norm: f64) {
        let gap_ms = s.at_ms - self.last_ms;
        self.last_ms = s.at_ms;
        for (acc, v) in self.sum.iter_mut().zip(s.acc_mg) {
            *acc += v;
        }
        self.count += 1;
        self.window.push_back(WindowSample {
            at_ms: s.at_ms,
            acc_mg: s.acc_mg,
            gyro_norm,
            gap_ms,
        });
        while self
            .window
            .front()
            .is_some_and(|w| s.at_ms - w.at_ms >= HOLD_MS)
        {
            self.window.pop_front();
        }
    }
}

/// Lo stato di un'IMU.
#[derive(Debug, Clone, PartialEq, Default)]
struct ImuState {
    /// L'`at_ms` dell'ultimo campione accettato.
    last_ms: Option<u64>,
    series: Option<Series>,
}

/// Il monitor della posa: segue la serie ferma di ciascuna IMU sul tempo
/// della scheda.
///
/// Una serie è fatta di campioni consecutivi in cui ogni nuovo campione dista
/// meno di `PROCEDURE.still_mg` dalla media della serie (prima di
/// aggiungerlo), ha il giroscopio sotto `PROCEDURE.gyro_rad_s` e arriva al
/// massimo `PROCEDURE.max_gap_ms` dopo il precedente; un campione che non
/// rispetta una delle tre apre una serie nuova, che comincia da lui.
///
/// Il monitor non ha un orologio: vede solo il tempo dei campioni. Se smette
/// di arrivare una sola IMU, il verdetto lo vede dal distacco fra le due; se
/// smettono tutte e due, l'ultimo verdetto resterebbe valido. Quel caso
/// spetta al chiamante, che ha l'orologio: deve togliere lui lo stato
/// "pronta" quando i dati non arrivano più e chiamare `reset` quando cade il
/// collegamento.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PoseMonitor {
    imu: [ImuState; 2],
}

impl PoseMonitor {
    pub fn new() -> Self {
        Self::default()
    }

    /// Aggiunge un campione dell'IMU `imu` (0 o 1; le altre si ignorano).
    ///
    /// La serie si forma con le soglie di `PROCEDURE`, campione per campione,
    /// perché qui non arriva nessuna tolleranza: una `tol` più stretta passata
    /// a `verdict` vale lo stesso, perché il verdetto ricontrolla con la sua la
    /// dispersione, il giroscopio e il buco più lungo della finestra; una più
    /// larga non ha
    /// effetto, perché la serie si è già spezzata ai limiti della procedura.
    ///
    /// Un campione con `at_ms` non maggiore dell'ultimo si scarta. Se però è
    /// indietro di più di `PROCEDURE.max_gap_ms`, la scheda è ripartita: il
    /// monitor si azzera (serie e tempi di tutte e due le IMU), tiene il
    /// campione e risponde vero. Un riavvio interrompe la calibrazione nel
    /// firmware: il chiamante deve scartare le pose confermate, che tiene
    /// lui, azzerare il suo `ThermalTrend` e far ripartire la sessione.
    ///
    /// Il riconoscimento del riavvio è solo un aiuto: se la scheda era accesa
    /// da pochi secondi quando è ripartita, il tempo nuovo non torna indietro
    /// abbastanza e il riavvio non si vede. Il chiamante resta tenuto a
    /// chiamare `reset` quando cade il collegamento.
    ///
    /// Un campione con un valore non finito chiude la serie senza aprirne
    /// un'altra.
    #[must_use = "vero dopo un riavvio della scheda: il chiamante scarta le pose \
                  confermate e azzera l'andamento della temperatura"]
    pub fn push(&mut self, imu: usize, s: ImuSample) -> bool {
        let Some(last) = self.imu.get(imu).map(|state| state.last_ms) else {
            return false;
        };
        let mut rebooted = false;
        if let Some(last) = last.filter(|&last| s.at_ms <= last) {
            if last - s.at_ms <= PROCEDURE.max_gap_ms {
                return false;
            }
            self.reset();
            rebooted = true;
        }
        let state = &mut self.imu[imu];
        state.last_ms = Some(s.at_ms);
        let finite = s.acc_mg.iter().chain(&s.gyro_rad_s).all(|v| v.is_finite());
        if !finite {
            state.series = None;
            return rebooted;
        }
        let gyro_norm = norm(s.gyro_rad_s);
        let still = |series: &Series| {
            s.at_ms - series.last_ms <= PROCEDURE.max_gap_ms
                && norm(sub(s.acc_mg, series.mean())) < PROCEDURE.still_mg
                && gyro_norm < PROCEDURE.gyro_rad_s
        };
        match &mut state.series {
            Some(series) if still(series) => series.add(&s, gyro_norm),
            _ => state.series = Some(Series::start(&s, gyro_norm)),
        }
        rebooted
    }

    /// Dimentica tutti i campioni.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// La media della serie in corso di ciascuna IMU.
    pub fn means(&self) -> [Option<V3>; 2] {
        self.imu
            .each_ref()
            .map(|state| state.series.as_ref().map(Series::mean))
    }

    /// Il verdetto sulla posa `pose`. `confirmed` ha i vettori delle due IMU
    /// misurati alla conferma di ogni posa già fatta; `level_checked` dice se
    /// il piano è stato controllato con la livella.
    ///
    /// `tol` vale per angoli, dispersione, giroscopio, buchi e distacco fra
    /// le IMU. La serie si è formata con `PROCEDURE` (vedi `push`); il
    /// verdetto ricontrolla con `tol` la dispersione, il giroscopio e il buco
    /// più lungo fra i campioni degli ultimi 1300 ms di ogni serie, che sono
    /// quelli della permanenza. Così una `tol` più stretta della procedura si
    /// rispetta, mentre una più larga non allenta l'immobilità. La posa non è
    /// pronta (`streams_ok` falso) se gli ultimi campioni delle due IMU
    /// distano più di `tol.max_gap_ms`: uno dei due flussi si è fermato.
    pub fn verdict(
        &self,
        pose: AccelPose,
        confirmed: &[[V3; 2]],
        level_checked: bool,
        tol: &Tolerances,
    ) -> PoseVerdict {
        let limit_deg = limit_deg(pose, tol);
        let imu = [0, 1].map(|i| {
            let others: Vec<V3> = confirmed.iter().map(|c| c[i]).collect();
            check(self.imu[i].series.as_ref(), pose, &others, limit_deg, tol)
        });
        let disagreement_deg = match (imu[0].mean_mg, imu[1].mean_mg) {
            (Some(a), Some(b)) => angle_deg(a, b),
            _ => None,
        };
        let disagree = disagreement_deg.is_some_and(|d| d > tol.disagreement_deg);
        let hold = if imu.iter().all(|c| c.angle_ok) {
            let still_ms = imu[0].still_ms.min(imu[1].still_ms);
            (still_ms as f32 / HOLD_MS as f32).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let streams_gap_ms = match (self.imu[0].last_ms, self.imu[1].last_ms) {
            (Some(a), Some(b)) => Some(a.abs_diff(b)),
            _ => None,
        };
        let streams_ok = streams_gap_ms.is_some_and(|g| g <= tol.max_gap_ms);
        let ready = streams_ok
            && imu
                .iter()
                .all(|c| c.still_ok && c.angle_ok && c.separation_ok)
            && (pose != AccelPose::Level || level_checked);
        PoseVerdict {
            pose,
            imu,
            disagreement_deg,
            disagree,
            streams_gap_ms,
            streams_ok,
            level_checked,
            hold,
            ready,
        }
    }
}

/// I controlli di un'IMU sulla sua serie in corso.
fn check(
    series: Option<&Series>,
    pose: AccelPose,
    confirmed: &[V3],
    limit_deg: f64,
    tol: &Tolerances,
) -> ImuCheck {
    let Some(series) = series else {
        return ImuCheck {
            mean_mg: None,
            angle_deg: None,
            spread_mg: None,
            gyro_rad_s: None,
            still_ms: 0,
            gap_ms: None,
            separation_deg: None,
            angle_ok: false,
            still_ok: false,
            separation_ok: confirmed.is_empty(),
        };
    };
    let mean = series.mean();
    let angle = angle_deg(mean, pose.expected_mg());
    let spread = series
        .window
        .iter()
        .map(|w| norm(sub(w.acc_mg, mean)))
        .fold(0.0, f64::max);
    let gyro = series
        .window
        .iter()
        .map(|w| w.gyro_norm)
        .fold(0.0, f64::max);
    let gap = series.window.iter().map(|w| w.gap_ms).max().unwrap_or(0);
    let still_ms = series.last_ms - series.first_ms;
    // Un angolo che non si può calcolare (vettore nullo) non dimostra la
    // separazione.
    let separation = if confirmed.is_empty() {
        None
    } else {
        confirmed
            .iter()
            .map(|c| angle_deg(mean, *c))
            .collect::<Option<Vec<f64>>>()
            .map(|angles| angles.into_iter().fold(f64::INFINITY, f64::min))
    };
    ImuCheck {
        mean_mg: Some(mean),
        angle_deg: angle,
        spread_mg: Some(spread),
        gyro_rad_s: Some(gyro),
        still_ms,
        gap_ms: Some(gap),
        separation_deg: separation,
        angle_ok: angle.is_some_and(|a| a <= limit_deg),
        still_ok: still_ms >= HOLD_MS
            && spread < tol.still_mg
            && gyro < tol.gyro_rad_s
            && gap <= tol.max_gap_ms,
        separation_ok: confirmed.is_empty() || separation.is_some_and(|s| s >= tol.separation_deg),
    }
}

/// Finestra della stabilità termica, in ms (scelta della procedura): un minuto
/// basta a vedere se la temperatura si muove ancora, e la condizione è un
/// consiglio, non un blocco.
pub const THERMAL_WINDOW_MS: u64 = 60_000;

/// Pendenza sotto cui la temperatura si dice ferma, in °C/min (scelta della
/// procedura). ArduPilot non dà nessun ritmo per le sei pose e non blocca mai
/// una calibrazione a freddo: registra solo la temperatura in
/// `INS_ACCn_CALTEMP`. L'unico ritmo ufficiale, nella calibrazione termica
/// delle IMU (un'altra procedura), chiama «non scalda più» meno di 0,5 °C
/// guadagnati in 10 min. Qui 0,5 °C/min su un minuto: precisa ma non
/// paranoica, e solo come consiglio.
pub const THERMAL_STABLE_C_PER_MIN: f64 = 0.5;

/// Distanza massima fra due temperature consecutive, in ms (scelta della
/// procedura): oltre, la storia riparte.
pub const THERMAL_MAX_GAP_MS: u64 = 5_000;

/// L'andamento della temperatura di un'IMU sull'ultimo minuto.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ThermalTrend {
    /// I campioni (ms, °C), senza buchi di più di 5 s: gli ultimi 60 s più
    /// al massimo uno più vecchio, che dimostra che i dati coprono la
    /// finestra intera. Per l'assenza di buchi è più vecchio dell'inizio
    /// della finestra di 5 s al massimo.
    samples: VecDeque<(u64, f32)>,
}

/// Quello che la storia tenuta dice, per mostrarlo con i numeri veri: la
/// temperatura del primo e dell'ultimo campione, quanto tempo coprono e
/// quanti sono.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalSpan {
    pub from_c: f32,
    pub to_c: f32,
    /// Dal primo all'ultimo campione, in ms sul tempo della scheda.
    pub span_ms: u64,
    pub samples: usize,
    /// La pendenza in °C/min, solo quando i campioni coprono la finestra
    /// intera: su un tratto più corto un numero non vorrebbe dire niente.
    pub slope_c_per_min: Option<f64>,
}

impl ThermalTrend {
    pub fn new() -> Self {
        Self::default()
    }

    /// Aggiunge una temperatura sul tempo della scheda. Una temperatura non
    /// finita si scarta. Un campione che arriva più di 5 s dopo il precedente,
    /// o più di 5 s prima (la scheda è ripartita), fa ripartire la storia da
    /// lui; uno indietro di 5 s o meno si scarta.
    pub fn push(&mut self, at_ms: u64, temp_c: f32) {
        if !temp_c.is_finite() {
            return;
        }
        if let Some(&(last, _)) = self.samples.back() {
            if at_ms <= last && last - at_ms <= THERMAL_MAX_GAP_MS {
                return;
            }
            if at_ms.abs_diff(last) > THERMAL_MAX_GAP_MS {
                self.samples.clear();
            }
        }
        self.samples.push_back((at_ms, temp_c));
        while self
            .samples
            .get(1)
            .is_some_and(|&(t, _)| at_ms - t >= THERMAL_WINDOW_MS)
        {
            self.samples.pop_front();
        }
    }

    /// La pendenza dei minimi quadrati sui campioni tenuti, in °C/min;
    /// `None` con meno di due campioni.
    pub fn slope_c_per_min(&self) -> Option<f64> {
        if self.samples.len() < 2 {
            return None;
        }
        let &(t0, _) = self.samples.front()?;
        let n = self.samples.len() as f64;
        let points = || {
            self.samples
                .iter()
                .map(move |&(t, c)| ((t - t0) as f64 / 60_000.0, f64::from(c)))
        };
        let (sx, sy) = points().fold((0.0, 0.0), |(sx, sy), (x, y)| (sx + x, sy + y));
        let (mx, my) = (sx / n, sy / n);
        let (sxy, sxx) = points().fold((0.0, 0.0), |(sxy, sxx), (x, y)| {
            (sxy + (x - mx) * (y - my), sxx + (x - mx) * (x - mx))
        });
        // I tempi sono tutti diversi, quindi `sxx` è positivo.
        Some(sxy / sxx)
    }

    /// Il primo e l'ultimo campione tenuti, il tempo fra loro, il numero dei
    /// campioni e, se coprono la finestra, la pendenza; `None` senza campioni.
    pub fn span(&self) -> Option<ThermalSpan> {
        let (&(first, from_c), &(last, to_c)) = (self.samples.front()?, self.samples.back()?);
        let span_ms = last - first;
        Some(ThermalSpan {
            from_c,
            to_c,
            span_ms,
            samples: self.samples.len(),
            slope_c_per_min: if span_ms >= THERMAL_WINDOW_MS {
                self.slope_c_per_min()
            } else {
                None
            },
        })
    }

    /// Vero con una pendenza, in valore assoluto (la temperatura può salire o
    /// scendere), sotto 0,5 °C/min sull'ultimo minuto; `None` finché i dati
    /// senza buchi coprono meno di un minuto.
    pub fn stable(&self) -> Option<bool> {
        self.span()?
            .slope_c_per_min
            .map(|s| s.abs() < THERMAL_STABLE_C_PER_MIN)
    }
}

/// Rollio e beccheggio dalla gravità misurata, in radianti, con la formula
/// del firmware per il trim: rollio = atan2(−ay, −az), beccheggio =
/// atan2(ax, √(ay² + az²)).
pub fn attitude_from_gravity(acc_mg: V3) -> (f64, f64) {
    let [ax, ay, az] = acc_mg;
    // "+ 0.0" toglie lo zero negativo: con muso giù o su (ay = az = 0) il
    // rollio non è definito e vale 0, non ±180°.
    let roll = (-ay + 0.0).atan2(-az + 0.0);
    let pitch = ax.atan2(ay.hypot(az));
    (roll, pitch)
}

/// Il trim che calcolerà la scheda dalla gravità misurata, in gradi (rollio,
/// beccheggio).
pub fn trim_preview_deg(acc_mg: V3) -> (f64, f64) {
    let (roll, pitch) = attitude_from_gravity(acc_mg);
    (roll.to_degrees(), pitch.to_degrees())
}

/// Legge lo STATUSTEXT del trim «Trim OK: roll=0.52 pitch=-1.03 yaw=0.00»
/// (gradi, `crate::calib::firmware::TRIM_OK_PREFIX`; il formato è quello di
/// `AP_InertialSensor::_calculate_trim` su master 4.8.0-dev, campi separati da
/// uno spazio); l'imbardata si ignora. `None` per ogni altro testo, per un
/// altro formato e per valori non finiti: senza trim l'esito del livello
/// resta quello dell'ACK.
pub fn parse_trim_ok(text: &str) -> Option<(f32, f32)> {
    let rest = text
        .trim_end_matches(['\0', ' ', '\n', '\r'])
        .strip_prefix(crate::calib::firmware::TRIM_OK_PREFIX)?;
    let mut tokens = rest.split_whitespace();
    let value = |token: Option<&str>, key: &str| {
        token?
            .strip_prefix(key)?
            .parse::<f32>()
            .ok()
            .filter(|v| v.is_finite())
    };
    let roll = value(tokens.next(), "roll=")?;
    let pitch = value(tokens.next(), "pitch=")?;
    Some((roll, pitch))
}

#[cfg(test)]
mod tests {
    use super::*;

    const STEP_MS: u64 = 40;

    /// Il vettore di 1000 mG con direzione `base` (asse unitario) inclinato di
    /// `deg` gradi verso l'asse unitario `toward`, perpendicolare a `base`.
    fn tilted(base: V3, toward: V3, deg: f64) -> V3 {
        let (s, c) = deg.to_radians().sin_cos();
        [
            1000.0 * (base[0] * c + toward[0] * s),
            1000.0 * (base[1] * c + toward[1] * s),
            1000.0 * (base[2] * c + toward[2] * s),
        ]
    }

    /// Campioni ogni 40 ms da `from` a `to` compresi, per tutte e due le IMU.
    fn feed(m: &mut PoseMonitor, from: u64, to: u64, acc: [V3; 2], gyro: V3) {
        let mut t = from;
        while t <= to {
            for (imu, a) in acc.iter().enumerate() {
                let _ = m.push(
                    imu,
                    ImuSample {
                        at_ms: t,
                        acc_mg: *a,
                        gyro_rad_s: gyro,
                    },
                );
            }
            t += STEP_MS;
        }
    }

    fn verdict(m: &PoseMonitor, pose: AccelPose, level_checked: bool) -> PoseVerdict {
        m.verdict(pose, &[], level_checked, &PROCEDURE)
    }

    const LEVEL: V3 = [0.0, 0.0, -1000.0];

    #[test]
    fn level_still_becomes_ready_after_1300_ms() {
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 1280, [LEVEL; 2], [0.0; 3]);
        assert!(!verdict(&m, AccelPose::Level, true).ready);
        feed(&mut m, 1320, 1320, [LEVEL; 2], [0.0; 3]);
        let v = verdict(&m, AccelPose::Level, true);
        assert!(v.ready, "{v:?}");
        assert_eq!(v.hold, 1.0);
        assert_eq!(v.imu[0].still_ms, 1320);
        assert_eq!(m.means(), [Some(LEVEL); 2]);
    }

    #[test]
    fn a_30_mg_bump_restarts_the_hold() {
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 960, [LEVEL; 2], [0.0; 3]);
        feed(&mut m, 1000, 1000, [[30.0, 0.0, -1000.0], LEVEL], [0.0; 3]);
        // Il campione dell'urto apre una serie e il successivo, a 30 mG da
        // lui, un'altra: la permanenza riparte da 1040 ms e finisce a 2360.
        let mut t = 1040;
        while t <= 2320 {
            feed(&mut m, t, t, [LEVEL; 2], [0.0; 3]);
            let v = verdict(&m, AccelPose::Level, true);
            assert!(!v.ready, "pronto a {t} ms: {v:?}");
            if t == 1320 {
                assert!(v.hold < 1.0);
            }
            t += STEP_MS;
        }
        feed(&mut m, 2360, 2360, [LEVEL; 2], [0.0; 3]);
        assert!(verdict(&m, AccelPose::Level, true).ready);
    }

    #[test]
    fn a_dropout_is_not_held_time() {
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 200, [LEVEL; 2], [0.0; 3]);
        feed(&mut m, 2200, 2200, [LEVEL; 2], [0.0; 3]);
        let v = verdict(&m, AccelPose::Level, true);
        assert_eq!(v.imu[0].still_ms, 0, "{v:?}");
        assert!(!v.ready);
    }

    #[test]
    fn a_stopped_stream_is_never_ready() {
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 1400, [LEVEL; 2], [0.0; 3]);
        assert!(verdict(&m, AccelPose::Level, true).ready);
        // Solo l'IMU 1 continua: l'IMU 2 resta ferma a 1400 ms.
        let mut t = 1440;
        while t <= 2000 {
            let s = ImuSample {
                at_ms: t,
                acc_mg: LEVEL,
                gyro_rad_s: [0.0; 3],
            };
            let _ = m.push(0, s);
            t += STEP_MS;
        }
        let v = verdict(&m, AccelPose::Level, true);
        assert_eq!(v.streams_gap_ms, Some(600));
        assert!(!v.streams_ok);
        assert!(!v.ready);
        // Ogni altro esito è vero: il solo motivo è il distacco.
        assert!(v.imu.iter().all(|c| c.still_ok && c.angle_ok));
        assert_eq!(v.hold, 1.0);

        let m = PoseMonitor::new();
        let v = verdict(&m, AccelPose::Level, true);
        assert_eq!(v.streams_gap_ms, None);
        assert!(!v.streams_ok);
    }

    #[test]
    fn the_500_ms_limit_at_its_boundaries() {
        let sample = |at_ms| ImuSample {
            at_ms,
            acc_mg: LEVEL,
            gyro_rad_s: [0.0; 3],
        };
        // Buco nella serie: 500 ms continuano, 520 ms la spezzano.
        for (next, still_ms) in [(1460, 1460), (1480, 0)] {
            let mut m = PoseMonitor::new();
            feed(&mut m, 0, 960, [LEVEL; 2], [0.0; 3]);
            feed(&mut m, next, next, [LEVEL; 2], [0.0; 3]);
            let v = verdict(&m, AccelPose::Level, true);
            assert_eq!(v.imu[0].still_ms, still_ms, "campione a {next} ms");
        }
        // Passo indietro: 500 ms si scartano, 501 ms sono un riavvio.
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 1400, [LEVEL; 2], [0.0; 3]);
        assert!(!m.push(0, sample(900)));
        assert_eq!(m.means(), [Some(LEVEL); 2]);
        assert!(m.push(0, sample(899)));
        assert_eq!(m.means(), [Some(LEVEL), None]);
        // Distacco fra i flussi: 500 ms vanno di pari passo, 501 no.
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 1400, [LEVEL; 2], [0.0; 3]);
        let mut t = 1440;
        while t <= 1880 {
            let _ = m.push(1, sample(t));
            t += STEP_MS;
        }
        let _ = m.push(1, sample(1900));
        let v = verdict(&m, AccelPose::Level, true);
        assert_eq!(v.streams_gap_ms, Some(500));
        assert!(v.streams_ok && v.ready, "{v:?}");
        let _ = m.push(1, sample(1901));
        let v = verdict(&m, AccelPose::Level, true);
        assert_eq!(v.streams_gap_ms, Some(501));
        assert!(!v.streams_ok && !v.ready);
    }

    #[test]
    fn a_stricter_gap_limit_is_honoured() {
        // Un buco di 200 ms negli ultimi 1300 ms: dentro i 500 ms della
        // procedura, fuori dai 100.
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 1000, [LEVEL; 2], [0.0; 3]);
        feed(&mut m, 1200, 1600, [LEVEL; 2], [0.0; 3]);
        let v = verdict(&m, AccelPose::Level, true);
        assert!(v.ready, "{v:?}");
        assert_eq!(v.imu[0].gap_ms, Some(200));
        let strict = Tolerances {
            max_gap_ms: 100,
            ..PROCEDURE
        };
        let v = m.verdict(AccelPose::Level, &[], true, &strict);
        assert!(!v.imu[0].still_ok);
        assert!(!v.ready);
        // Fuori dalla finestra il buco non conta più.
        feed(&mut m, 1640, 2600, [LEVEL; 2], [0.0; 3]);
        let v = m.verdict(AccelPose::Level, &[], true, &strict);
        assert_eq!(v.imu[0].gap_ms, Some(40));
        assert!(v.ready, "{v:?}");
    }

    #[test]
    fn a_board_reboot_resets_the_monitor() {
        let sample = |at_ms| ImuSample {
            at_ms,
            acc_mg: LEVEL,
            gyro_rad_s: [0.0; 3],
        };
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 1400, [LEVEL; 2], [0.0; 3]);
        // Indietro di 400 ms, dentro la distanza massima: si scarta.
        assert!(!m.push(0, sample(1000)));
        assert_eq!(m.means(), [Some(LEVEL); 2]);
        assert_eq!(verdict(&m, AccelPose::Level, true).imu[0].still_ms, 1400);
        // Indietro di 1300 ms: la scheda è ripartita, si azzera tutto e il
        // campione si tiene.
        assert!(m.push(0, sample(100)));
        assert_eq!(m.means(), [Some(LEVEL), None]);
        let v = verdict(&m, AccelPose::Level, true);
        assert_eq!(v.imu[0].still_ms, 0);
        assert!(!v.ready);
        // I tempi nuovi valgono per tutte e due le IMU.
        assert!(!m.push(1, sample(140)));
        assert_eq!(m.means(), [Some(LEVEL); 2]);
    }

    #[test]
    fn a_stricter_tolerance_is_honoured() {
        // Rumore di ±10 mG: dentro i 25 mG della procedura, fuori dai 5.
        let mut m = PoseMonitor::new();
        let mut t = 0;
        while t <= 1400 {
            let x = if (t / STEP_MS).is_multiple_of(2) {
                10.0
            } else {
                -10.0
            };
            feed(&mut m, t, t, [[x, 0.0, -1000.0]; 2], [0.0; 3]);
            t += STEP_MS;
        }
        assert!(verdict(&m, AccelPose::Level, true).ready);
        // 36 campioni alterni: la media è nulla in X, l'ultimo vale −10.
        assert_eq!(m.means(), [Some(LEVEL); 2]);
        let strict = Tolerances {
            still_mg: 5.0,
            ..PROCEDURE
        };
        let v = m.verdict(AccelPose::Level, &[], true, &strict);
        assert!(!v.imu[0].still_ok);
        assert!(!v.ready);
    }

    #[test]
    fn a_slow_drift_is_not_still() {
        // Ogni campione sta a 24 mG dalla media della serie, quindi la serie
        // non si spezza mai, ma la media scivola: i primi campioni della
        // finestra finiscono oltre i 25 mG.
        let mut m = PoseMonitor::new();
        let mut sum_x = 0.0;
        let mut count = 1.0;
        feed(&mut m, 0, 0, [[0.0, 1000.0, 0.0]; 2], [0.0; 3]);
        let mut t = STEP_MS;
        while t <= 1320 {
            let acc = [sum_x / count + 24.0, 1000.0, 0.0];
            feed(&mut m, t, t, [acc; 2], [0.0; 3]);
            sum_x += acc[0];
            count += 1.0;
            t += STEP_MS;
        }
        let v = verdict(&m, AccelPose::LeftDown, false);
        for c in &v.imu {
            assert!(c.still_ms >= 1300, "{c:?}");
            assert!(c.angle_ok, "{c:?}");
            assert!(c.spread_mg.unwrap() > PROCEDURE.still_mg, "{c:?}");
        }
        assert!(!v.ready);
    }

    #[test]
    fn pose_tolerance_is_15_degrees() {
        for (deg, ok) in [(14.9, true), (15.1, false)] {
            let mut m = PoseMonitor::new();
            let acc = tilted([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], deg);
            feed(&mut m, 0, 1400, [acc; 2], [0.0; 3]);
            let v = verdict(&m, AccelPose::LeftDown, false);
            for c in &v.imu {
                assert_eq!(c.angle_ok, ok, "{deg}°: {c:?}");
            }
            assert_eq!(v.ready, ok, "{deg}°");
        }
    }

    #[test]
    fn level_needs_5_degrees_and_the_spirit_level() {
        let cases = [(4.9, false, false), (4.9, true, true), (5.1, true, false)];
        for (deg, level_checked, ready) in cases {
            let mut m = PoseMonitor::new();
            let acc = tilted([0.0, 0.0, -1.0], [1.0, 0.0, 0.0], deg);
            feed(&mut m, 0, 1400, [acc; 2], [0.0; 3]);
            let v = verdict(&m, AccelPose::Level, level_checked);
            assert_eq!(v.ready, ready, "{deg}°, livella {level_checked}");
            assert_eq!(v.level_checked, level_checked);
        }
    }

    #[test]
    fn separation_below_60_degrees_blocks() {
        let acc = [0.0, 1000.0, 0.0];
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 1400, [acc; 2], [0.0; 3]);
        for (deg, ok) in [(59.0, false), (61.0, true)] {
            let c = tilted([0.0, 1.0, 0.0], [0.0, 0.0, -1.0], deg);
            let v = m.verdict(AccelPose::LeftDown, &[[c, c]], false, &PROCEDURE);
            for imu in &v.imu {
                let sep = imu.separation_deg.unwrap();
                assert!((sep - deg).abs() < 1e-6, "{sep}");
                assert_eq!(imu.separation_ok, ok, "{deg}°");
            }
            assert_eq!(v.ready, ok, "{deg}°");
        }
        let v = m.verdict(AccelPose::LeftDown, &[], false, &PROCEDURE);
        assert_eq!(v.imu[0].separation_deg, None);
        assert!(v.imu[0].separation_ok);
    }

    #[test]
    fn imu_disagreement_is_flagged_not_blocking() {
        let mut m = PoseMonitor::new();
        let imu2 = tilted([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 11.0);
        feed(&mut m, 0, 1400, [[1000.0, 0.0, 0.0], imu2], [0.0; 3]);
        let v = verdict(&m, AccelPose::NoseUp, false);
        let d = v.disagreement_deg.unwrap();
        assert!((d - 11.0).abs() < 1e-6, "{d}");
        assert!(v.disagree);
        assert!(v.ready, "{v:?}");
    }

    #[test]
    fn gyro_over_0_1_rad_s_is_never_still() {
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 2000, [LEVEL; 2], [0.11, 0.0, 0.0]);
        let v = verdict(&m, AccelPose::Level, true);
        for c in &v.imu {
            assert_eq!(c.still_ms, 0);
            assert!(!c.still_ok);
        }
        assert!(!v.ready);
        assert_eq!(v.hold, 0.0);
    }

    #[test]
    fn missing_imu_and_bad_samples_never_ready_nor_panic() {
        let mut m = PoseMonitor::new();
        let mut t = 0;
        while t <= 1400 {
            let s = ImuSample {
                at_ms: t,
                acc_mg: LEVEL,
                gyro_rad_s: [0.0; 3],
            };
            let _ = m.push(0, s);
            let _ = m.push(7, s);
            t += STEP_MS;
        }
        let v = verdict(&m, AccelPose::Level, true);
        assert_eq!(v.imu[1].mean_mg, None);
        assert_eq!(v.imu[1].angle_deg, None);
        assert!(!v.ready);
        assert_eq!(v.hold, 0.0);
        assert_eq!(v.disagreement_deg, None);

        // Un campione non finito interrompe la serie; uno nullo non ha
        // direzione; uno con il tempo di poco all'indietro si scarta.
        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 1400, [LEVEL; 2], [0.0; 3]);
        feed(&mut m, 1440, 1440, [[f64::NAN, 0.0, 0.0], LEVEL], [0.0; 3]);
        let v = verdict(&m, AccelPose::Level, true);
        assert_eq!(v.imu[0].mean_mg, None);
        assert!(!v.ready);
        feed(&mut m, 1200, 1200, [LEVEL; 2], [0.0; 3]);
        assert_eq!(m.means()[0], None);

        let mut m = PoseMonitor::new();
        feed(&mut m, 0, 1400, [[0.0; 3]; 2], [0.0; 3]);
        let v = m.verdict(AccelPose::Back, &[[[0.0; 3]; 2]], false, &PROCEDURE);
        assert_eq!(v.imu[0].angle_deg, None);
        assert!(!v.imu[0].separation_ok);
        assert!(!v.ready);

        m.reset();
        assert_eq!(m.means(), [None, None]);
    }

    #[test]
    fn attitude_from_gravity_for_each_pose() {
        let expected = [
            (0.0, 0.0),
            (-90.0, 0.0),
            (90.0, 0.0),
            (0.0, -90.0),
            (0.0, 90.0),
            (180.0, 0.0),
        ];
        for (pose, (roll, pitch)) in AccelPose::ALL.into_iter().zip(expected) {
            let (r, p) = attitude_from_gravity(pose.expected_mg());
            let (r, p) = (r.to_degrees(), p.to_degrees());
            // Solo a pancia in su il segno del rollio è libero: ±180°.
            let back = pose == AccelPose::Back;
            let r_ok = if back {
                (r.abs() - 180.0).abs() < 1e-9
            } else {
                (r - roll).abs() < 1e-9
            };
            assert!(r_ok && (p - pitch).abs() < 1e-9, "{pose:?}: ({r}, {p})");
            // L'assetto del disegno coincide con quello della gravità attesa.
            let (ar, ap) = pose.attitude_rad();
            let ar = f64::from(ar.to_degrees());
            let ar_ok = if back {
                (ar.abs() - 180.0).abs() < 1e-4
            } else {
                (ar - roll).abs() < 1e-4
            };
            assert!(ar_ok, "{pose:?}: rollio del disegno {ar}");
            assert!(
                (f64::from(ap.to_degrees()) - pitch).abs() < 1e-4,
                "{pose:?}"
            );
        }
    }

    #[test]
    fn trim_preview_matches_the_firmware_formula() {
        let (r, p) = trim_preview_deg([0.0, 17.452, -999.848]);
        assert!((r + 1.0).abs() < 0.01, "{r}");
        assert!(p.abs() < 1e-9, "{p}");
        let (_, p) = trim_preview_deg([-17.452, 0.0, -999.848]);
        assert!((p + 1.0).abs() < 0.01, "{p}");
    }

    #[test]
    fn parse_trim_ok() {
        assert_eq!(
            super::parse_trim_ok("Trim OK: roll=0.52 pitch=-1.03"),
            Some((0.52, -1.03))
        );
        // Il firmware aggiunge l'imbardata, che qui non serve.
        assert_eq!(
            super::parse_trim_ok("Trim OK: roll=0.52 pitch=-1.03 yaw=0.00"),
            Some((0.52, -1.03))
        );
        // Il formato del firmware separa i campi con uno spazio: un altro
        // formato non dà un trim.
        assert_eq!(
            super::parse_trim_ok("Trim OK: roll=0.52, pitch=-1.03, yaw=0.00"),
            None
        );
        assert_eq!(
            super::parse_trim_ok("trim over maximum of 10 degrees"),
            None
        );
        assert_eq!(super::parse_trim_ok("Trim rejected"), None);
        assert_eq!(super::parse_trim_ok("Trim OK: roll=nan pitch=0"), None);
        assert_eq!(super::parse_trim_ok("Trim OK: roll=1.0"), None);
    }

    /// Un rumore deterministico in ±`amp` (generatore congruenziale), per
    /// temperature realistiche senza dipendenze nuove.
    fn noise(seed: u64, amp: f64) -> impl FnMut() -> f64 {
        let mut x = seed;
        move || {
            x = x
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            ((x >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0) * amp
        }
    }

    /// La temperatura come la manda la scheda: centesimi di grado
    /// (`int16_t(get_temperature()*100)`), qui arrotondati a 0,01 °C.
    fn quantised(c: f64) -> f32 {
        ((c * 100.0).round() / 100.0) as f32
    }

    /// Alimenta `t` da `from` a `to` ms ogni `step` ms con la temperatura `c(ms)`
    /// più il rumore `jitter`.
    fn feed_thermal(
        t: &mut ThermalTrend,
        (from, to, step): (u64, u64, u64),
        c: impl Fn(u64) -> f64,
        jitter: &mut impl FnMut() -> f64,
    ) {
        let mut ms = from;
        while ms <= to {
            t.push(ms, quantised(c(ms) + jitter()));
            ms += step;
        }
    }

    #[test]
    fn thermal_trend_needs_one_minute() {
        for (rate, stable) in [(0.3, true), (0.7, false)] {
            let mut t = ThermalTrend::new();
            for s in 0..=65u64 {
                t.push(s * 1000, 30.0 + (rate * s as f64 / 60.0) as f32);
            }
            let slope = t.slope_c_per_min().unwrap_or(f64::NAN);
            assert!((slope - rate).abs() < 0.01, "{slope}");
            assert_eq!(t.stable(), Some(stable));
        }
        let mut t = ThermalTrend::new();
        for s in 0..=50u64 {
            t.push(s * 1000, 30.0);
        }
        assert_eq!(t.stable(), None);
        // La pendenza non si dà su 50 s, il resto sì.
        assert_eq!(
            t.span(),
            Some(ThermalSpan {
                from_c: 30.0,
                to_c: 30.0,
                span_ms: 50_000,
                samples: 51,
                slope_c_per_min: None
            })
        );
        t.push(51_000, f32::NAN);
        assert_eq!(t.span().map(|s| s.samples), Some(51));
        assert_eq!(ThermalTrend::new().slope_c_per_min(), None);
        assert_eq!(ThermalTrend::new().span(), None);
        assert_eq!(ThermalTrend::new().stable(), None);
        // Due campioni a 10 minuti di distanza non coprono la finestra.
        let mut t = ThermalTrend::new();
        t.push(0, 30.0);
        t.push(600_000, 30.0);
        assert_eq!(t.stable(), None);
        assert_eq!(THERMAL_WINDOW_MS, 60_000);
        assert_eq!(THERMAL_STABLE_C_PER_MIN, 0.5);
    }

    /// Temperatura ferma a 29,9 °C con ±0,05 °C di rumore e i centesimi della
    /// scheda, a 2 e a 10 Hz: la pendenza è quasi zero, non 1,64.
    #[test]
    fn a_still_noisy_temperature_is_stable_at_2_and_10_hz() {
        for (step, seed) in [(500, 1), (100, 2), (500, 3)] {
            let mut t = ThermalTrend::new();
            let mut j = noise(seed, 0.05);
            feed_thermal(&mut t, (0, 180_000, step), |_| 29.9, &mut j);
            let span = t.span().unwrap_or_else(|| panic!("{step}"));
            let slope = span.slope_c_per_min.unwrap_or(f64::NAN);
            assert!(slope.abs() < 0.1, "{step} ms: {slope}");
            assert_eq!(t.stable(), Some(true));
            assert!(span.span_ms >= THERMAL_WINDOW_MS);
            assert!(span.span_ms <= THERMAL_WINDOW_MS + step, "{span:?}");
            assert!((span.from_c - 29.9).abs() <= 0.06 && (span.to_c - 29.9).abs() <= 0.06);
        }
    }

    /// Un riscaldamento vero (35 − 10·e^(−t/2 min)): a 2 min la pendenza è
    /// quella della curva sull'ultimo minuto (≈ 2,4 °C/min) e non è stabile;
    /// a 15 min i campioni del riscaldamento sono tutti fuori dalla finestra
    /// e lo è.
    #[test]
    fn the_warm_up_leaves_the_window() {
        let curve = |ms: u64| 35.0 - 10.0 * (-(ms as f64) / 120_000.0).exp();
        let mut t = ThermalTrend::new();
        let mut j = noise(7, 0.05);
        feed_thermal(&mut t, (0, 120_000, 200), curve, &mut j);
        let slope = t.slope_c_per_min().unwrap_or(f64::NAN);
        // Pendenza della curva a metà dell'ultimo minuto (90 s).
        let expected = 5.0 * (-0.75f64).exp();
        assert!((slope - expected).abs() < 0.1, "{slope} {expected}");
        assert_eq!(t.stable(), Some(false));
        feed_thermal(&mut t, (120_200, 900_000, 200), curve, &mut j);
        let span = t.span().unwrap_or_else(|| panic!("vuoto"));
        assert_eq!(t.stable(), Some(true), "{span:?}");
        assert!(span.span_ms <= THERMAL_WINDOW_MS + 200, "{span:?}");
        assert!((span.to_c - span.from_c).abs() < 0.15, "{span:?}");
    }

    /// La frequenza che cambia (2 Hz, poi 50 Hz durante una calibrazione,
    /// poi di nuovo 2 Hz) non sposta la pendenza di una rampa.
    #[test]
    fn a_stream_rate_change_does_not_bend_the_slope() {
        let ramp = |ms: u64| 30.0 + 0.3 * ms as f64 / 60_000.0;
        let mut t = ThermalTrend::new();
        let mut j = noise(11, 0.05);
        feed_thermal(&mut t, (0, 40_000, 500), ramp, &mut j);
        feed_thermal(&mut t, (40_020, 60_000, 20), ramp, &mut j);
        feed_thermal(&mut t, (60_500, 100_000, 500), ramp, &mut j);
        let slope = t.slope_c_per_min().unwrap_or(f64::NAN);
        assert!((slope - 0.3).abs() < 0.05, "{slope}");
        assert_eq!(t.stable(), Some(true));
    }

    /// Campioni scambiati a due a due (un ritardo nella coda): quelli
    /// indietro si scartano, gli altri entrano, e la storia non resta mai
    /// ferma sui campioni vecchi.
    #[test]
    fn reordered_samples_never_freeze_the_trend() {
        let mut t = ThermalTrend::new();
        for k in 0..700u64 {
            let ms = (k ^ 1) * 100;
            t.push(ms, 30.0);
            let last = t.samples.back().map(|&(m, _)| m);
            assert!(last.is_some_and(|l| l + 100 >= k * 100), "{k}: {last:?}");
        }
        assert_eq!(t.stable(), Some(true));
    }

    /// Un solo campione con l'ora avanti di 3 s blocca i successivi solo
    /// finché l'ora della scheda non lo supera; poi entrano di nuovo.
    #[test]
    fn one_sample_ahead_blocks_for_its_lead_only() {
        let mut t = ThermalTrend::new();
        for s in 0..=70u64 {
            t.push(s * 1000, 30.0);
        }
        t.push(73_000, 30.0);
        for ms in (71_000..=73_000).step_by(100) {
            t.push(ms, 30.0);
        }
        assert_eq!(t.samples.back().map(|&(m, _)| m), Some(73_000));
        t.push(73_100, 31.0);
        assert_eq!(t.samples.back(), Some(&(73_100, 31.0)));
    }

    /// Lo stesso istante più volte (la pagina legge l'ultimo campione a ogni
    /// giro dell'interfaccia): conta una volta sola.
    #[test]
    fn a_repeated_instant_counts_once() {
        let mut t = ThermalTrend::new();
        for s in 0..=65u64 {
            for _ in 0..5 {
                t.push(s * 1000, 30.0);
            }
        }
        assert_eq!(t.span().map(|s| s.samples), Some(61));
        assert_eq!(t.slope_c_per_min(), Some(0.0));
    }

    /// Un riavvio della scheda (l'ora torna indietro di più di 5 s) o un buco
    /// di più di 5 s (silenzio del collegamento, telemetria scaduta): la
    /// storia riparte dal nuovo campione, senza un campione di prima.
    #[test]
    fn a_restart_or_a_gap_drops_the_old_samples() {
        let warm = |t: &mut ThermalTrend| {
            for s in 0..=180u64 {
                t.push(s * 1000, 25.0 + s as f32 * 0.05);
            }
            assert_eq!(t.stable(), Some(false));
        };
        let mut t = ThermalTrend::new();
        warm(&mut t);
        t.push(2_000, 40.0);
        assert_eq!(t.span().map(|s| (s.samples, s.from_c)), Some((1, 40.0)));
        let mut t = ThermalTrend::new();
        warm(&mut t);
        t.push(186_001, 40.0);
        assert_eq!(t.span().map(|s| (s.samples, s.from_c)), Some((1, 40.0)));
        // Esattamente 5 s: la storia resta.
        let mut t = ThermalTrend::new();
        warm(&mut t);
        t.push(185_000, 34.0);
        assert!(t.span().is_some_and(|s| s.samples > 2));
        // Un passo indietro di 3 s si scarta; uno di più di 5 s riparte.
        let mut t = ThermalTrend::new();
        for s in 0..=65u64 {
            t.push(s * 1000, 30.0);
        }
        t.push(62_000, 40.0);
        assert_eq!(t.stable(), Some(true));
        t.push(59_999, 40.0);
        assert_eq!(t.stable(), None);
        assert_eq!(t.slope_c_per_min(), None);
        t.push(60_999, 40.0);
        assert_eq!(t.slope_c_per_min(), Some(0.0));
    }

    /// Il campione più vecchio tenuto in più fa superare la finestra di un
    /// passo al massimo, anche con un campione ogni 4,9 s; e un inizio a 0 ms
    /// non va sotto zero.
    #[test]
    fn the_kept_span_exceeds_the_window_by_one_step_at_most() {
        let mut t = ThermalTrend::new();
        let mut ms = 0;
        while ms < 300_000 {
            t.push(ms, 30.0);
            let span = t.span().map_or(0, |s| s.span_ms);
            assert!(span < THERMAL_WINDOW_MS + 4_900, "{ms}: {span}");
            ms += 4_900;
        }
        assert_eq!(t.stable(), Some(true));
    }

    #[test]
    fn pose_params_round_trip() {
        assert_eq!(AccelPose::from_param(4.0), Some(AccelPose::NoseDown));
        for p in [16_777_215.0, 16_777_216.0, 0.0, 4.5, f32::NAN] {
            assert_eq!(AccelPose::from_param(p), None, "{p}");
        }
        for pose in AccelPose::ALL {
            assert_eq!(AccelPose::from_param(pose.param()), Some(pose));
        }
        let support: Vec<bool> = AccelPose::ALL.iter().map(|p| p.support()).collect();
        assert_eq!(support, [false, true, true, true, true, false]);
        assert_eq!(HOLD, Duration::from_millis(1300));
    }
}
