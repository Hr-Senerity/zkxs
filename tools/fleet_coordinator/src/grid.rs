use crate::geometry::{angle, Pose};
use base64::{engine::general_purpose::STANDARD, Engine};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{collections::HashMap, io::Cursor};

type Point = (f64, f64);
pub struct Grid {
    width: usize,
    height: usize,
    res: f64,
    origin: Pose,
    cells: Vec<u8>,
    walls: Vec<Point>,
    free: Vec<Point>,
}

fn sample(points: &[Point], n: usize) -> Vec<Point> {
    let count = n.min(points.len());
    (0..count)
        .map(|i| points[i * points.len() / count])
        .collect()
}

impl Grid {
    pub fn read(v: &Value) -> Result<Self, &'static str> {
        let w = v["width_px"].as_u64().ok_or("invalid grid dimensions")? as usize;
        let h = v["height_px"].as_u64().ok_or("invalid grid dimensions")? as usize;
        let res = v["resolution_m"]
            .as_f64()
            .ok_or("invalid grid resolution")?;
        let origin: Pose =
            serde_json::from_value(v["origin"].clone()).map_err(|_| "invalid grid origin")?;
        if w == 0
            || h == 0
            || w > 1024
            || h > 1024
            || !(0.001..=20.).contains(&res)
            || !origin.valid()
            || v["encoding"] != "occupancy_png8"
        {
            return Err("unsupported grid metadata");
        }
        let data = v["png_base64"].as_str().ok_or("missing PNG")?;
        if data.len() > 349528 {
            return Err("PNG too large");
        }
        let bytes = STANDARD.decode(data).map_err(|_| "invalid base64 PNG")?;
        let mut reader = png::Decoder::new(Cursor::new(bytes))
            .read_info()
            .map_err(|_| "invalid PNG")?;
        let info = reader.info();
        if info.width != w as u32
            || info.height != h as u32
            || info.color_type != png::ColorType::Grayscale
            || info.bit_depth != png::BitDepth::Eight
        {
            return Err("expected grayscale 8-bit map PNG");
        }
        let mut cells = vec![0; w * h];
        reader
            .next_frame(&mut cells)
            .map_err(|_| "invalid PNG frame")?;
        let mut walls = Vec::new();
        let mut free = Vec::new();
        // Sample evenly in the original map order while bounding coordinate allocations.
        let nwall = cells.iter().filter(|&&v| v < 64).count();
        let nfree = cells.iter().filter(|&&v| v >= 240).count();
        let (mut iw, mut ifree) = (0, 0);
        for (i, &val) in cells.iter().enumerate() {
            let take = if val < 64 {
                iw += 1;
                iw == 1 || iw * 512 / nwall != (iw - 1) * 512 / nwall
            } else if val >= 240 {
                ifree += 1;
                ifree == 1 || ifree * 256 / nfree != (ifree - 1) * 256 / nfree
            } else {
                false
            };
            if !take {
                continue;
            }
            let p = origin.apply(
                (i % w) as f64 * res + res / 2.,
                (h - i / w) as f64 * res - res / 2.,
            );
            if val < 64 {
                walls.push(p)
            } else {
                free.push(p)
            }
        }
        Ok(Self {
            width: w,
            height: h,
            res,
            origin,
            cells,
            walls,
            free,
        })
    }
    fn pixel(&self, x: f64, y: f64) -> Option<(isize, isize)> {
        let (dx, dy) = self.origin.inverse().apply(x, y);
        let col = (dx / self.res).floor() as isize;
        let row = self.height as isize - 1 - (dy / self.res).floor() as isize;
        (col >= 0 && row >= 0 && col < self.width as isize && row < self.height as isize)
            .then_some((col, row))
    }
    fn cell(&self, c: isize, r: isize) -> u8 {
        if c < 0 || r < 0 || c >= self.width as isize || r >= self.height as isize {
            205
        } else {
            self.cells[r as usize * self.width + c as usize]
        }
    }
}

#[derive(Clone, Copy, Default, Debug)]
struct Quality {
    score: f64,
    overlap: f64,
    matched: usize,
    residual: f64,
}

fn assess(target: &Grid, walls: &[Point], free: &[Point], t: Pose) -> Quality {
    let (mut known, mut hits, mut conflicts, mut tested) = (0, 0, 0, 0);
    let mut sum = 0.;
    for &(x, y) in walls {
        let p = t.apply(x, y);
        let Some((c, r)) = target.pixel(p.0, p.1) else {
            continue;
        };
        let val = target.cell(c, r);
        if val == 205 {
            continue;
        }
        known += 1;
        let mut best = 9;
        for dr in -1..=1 {
            for dc in -1..=1 {
                if dc * dc + dr * dr < best && target.cell(c + dc, r + dr) < 64 {
                    best = dc * dc + dr * dr
                }
            }
        }
        if best <= 2 {
            hits += 1;
            sum += best as f64
        }
    }
    for &(x, y) in free {
        let p = t.apply(x, y);
        if let Some((c, r)) = target.pixel(p.0, p.1) {
            let val = target.cell(c, r);
            if val != 205 {
                tested += 1;
                if val < 64 {
                    conflicts += 1
                }
            }
        }
    }
    if known == 0 || hits == 0 {
        return Quality::default();
    }
    let overlap = known as f64 / walls.len() as f64;
    let residual = (sum / hits as f64).sqrt() * target.res;
    let score = (hits as f64 / known as f64) * (0.3 + 0.7 * overlap)
        - 0.16 * sum / hits as f64
        - 0.25 * conflicts as f64 / tested.max(1) as f64;
    Quality {
        score,
        overlap,
        matched: hits,
        residual,
    }
}

fn informative(points: &[Point], res: f64) -> bool {
    if points.len() < 12 {
        return false;
    }
    let n = points.len() as f64;
    let (x, y) = points
        .iter()
        .fold((0., 0.), |(x, y), p| (x + p.0 / n, y + p.1 / n));
    let (xx, yy, xy) = points.iter().fold((0., 0., 0.), |(xx, yy, xy), p| {
        let (a, b) = (p.0 - x, p.1 - y);
        (xx + a * a / n, yy + b * b / n, xy + a * b / n)
    });
    xx * yy - xy * xy > res * res * (xx + yy)
}

impl Quality {
    fn json(self) -> Value {
        json!({
            "score": self.score,
            "known_overlap": self.overlap,
            "matched_occupied": self.matched,
            "residual_m": self.residual,
        })
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct DiagnosticCandidate {
    pub scored_direction: String,
    pub score: f64,
    pub known_overlap: f64,
    pub angle_delta_deg: f64,
    #[serde(default)]
    pub candidate_id: Option<String>,
    #[serde(default)]
    pub source_to_via: Option<Pose>,
    #[serde(default)]
    pub passes_quality: bool,
}

pub struct MatchReport {
    pub result: DirectionalResult,
    pub candidates: Vec<DiagnosticCandidate>,
}
type DirectionalResult = Result<(Pose, Value), &'static str>;

impl MatchReport {
    fn failed(reason: &'static str) -> Self {
        Self {
            result: Err(reason),
            candidates: Vec::new(),
        }
    }
}

// Transform the incoming vehicle's map into the registered via member's map.
pub fn align(source: &Grid, target: &Grid, initial: Option<Pose>) -> MatchReport {
    if !informative(&source.walls, source.res) || !informative(&target.walls, target.res) {
        return MatchReport::failed("INSUFFICIENT_GEOMETRY");
    }
    if initial.is_some_and(|pose| !pose.valid()) {
        return MatchReport::failed("INVALID_INITIAL");
    }
    let forward = align_one_way(source, target, initial);
    let reverse = align_one_way(target, source, initial.map(Pose::inverse));
    let center = centroid(&source.walls);
    let resolution = source.res.max(target.res);
    let selected = select_direction(forward.decision(), reverse.decision(), center, resolution);
    let candidates = describe_candidates(&forward, &reverse, selected, resolution);
    let result = selected.map(|(pose, quality, direction)| {
        let mut result = quality.json();
        result["scored_direction"] = json!(direction);
        result["source_to_via"] = assess(target, &source.walls, &source.free, pose).json();
        result["via_to_source"] =
            assess(source, &target.walls, &target.free, pose.inverse()).json();
        (pose, result)
    });
    MatchReport { result, candidates }
}

pub fn recheck_candidate(source: &Grid, target: &Grid, selected: Pose) -> DirectionalResult {
    let (pose, quality) = align(source, target, Some(selected)).result?;
    if !same_local_fit(
        pose,
        selected,
        centroid(&source.walls),
        source.res.max(target.res),
    ) {
        return Err("CANDIDATE_CHANGED");
    }
    Ok((pose, quality))
}

fn same_local_fit(a: Pose, b: Pose, center: Point, resolution: f64) -> bool {
    let (x, y) = a.apply(center.0, center.1);
    let (other_x, other_y) = b.apply(center.0, center.1);
    (x - other_x).hypot(y - other_y) <= 2.0 * resolution
        && angle(a.yaw_rad - b.yaw_rad).abs() <= 4.0_f64.to_radians()
}

type DirectionalMatch = Result<(Pose, Quality), &'static str>;
type Selection = Result<(Pose, Quality, &'static str), &'static str>;

struct Search {
    best: (Pose, Quality),
    competitors: Vec<(Pose, Quality)>,
}

impl Search {
    fn decision(&self) -> DirectionalMatch {
        let (_, q) = self.best;
        if !meets_gate(q) {
            Err("LOW_OVERLAP_OR_SCORE")
        } else if self.competitors.is_empty() {
            Ok(self.best)
        } else {
            Err("AMBIGUOUS_MATCH")
        }
    }
}

fn meets_gate(q: Quality) -> bool {
    !(q.score < 0.72 || q.overlap < 0.55 || q.matched < 12)
}

fn separate(a: Pose, b: Pose, distance: f64) -> bool {
    (a.x_m - b.x_m).hypot(a.y_m - b.y_m) > distance
        || angle(a.yaw_rad - b.yaw_rad).abs() > 15f64.to_radians()
}

fn describe_candidates(
    forward: &Search,
    reverse: &Search,
    selected: Selection,
    resolution: f64,
) -> Vec<DiagnosticCandidate> {
    let mut rows = Vec::new();
    if let Ok(best) = selected {
        rows.push(best);
    } else {
        for (search, backwards, direction) in [
            (forward, false, "source_to_via"),
            (reverse, true, "via_to_source"),
        ] {
            // Only directions which contributed to the ambiguity supply competitors.
            if matches!(selected, Err("AMBIGUOUS_MATCH")) && search.competitors.is_empty() {
                continue;
            }
            let express =
                |(p, q): (Pose, Quality)| (if backwards { p.inverse() } else { p }, q, direction);
            rows.push(express(search.best));
            rows.extend(search.competitors.iter().copied().map(express));
        }
        rows.sort_by(|a, b| b.1.score.total_cmp(&a.1.score));
        if matches!(selected, Err("LOW_OVERLAP_OR_SCORE")) {
            rows.truncate(1);
        } else if matches!(selected, Err("AMBIGUOUS_MATCH")) {
            let mut kept = Vec::new();
            for row in rows {
                if kept
                    .iter()
                    .all(|&(p, _, _)| separate(p, row.0, 12. * resolution))
                {
                    kept.push(row);
                }
            }
            rows = kept;
        }
    }
    let Some(&(best, _, _)) = rows.first() else {
        return Vec::new();
    };
    rows.into_iter()
        .map(|(p, q, direction)| DiagnosticCandidate {
            scored_direction: direction.into(),
            score: q.score,
            known_overlap: q.overlap,
            angle_delta_deg: angle(p.yaw_rad - best.yaw_rad).abs().to_degrees(),
            candidate_id: Some(uuid::Uuid::new_v4().to_string()),
            source_to_via: Some(p),
            passes_quality: meets_gate(q),
        })
        .collect()
}

fn select_direction(
    forward: DirectionalMatch,
    reverse: DirectionalMatch,
    center: Point,
    resolution: f64,
) -> Selection {
    match (forward, reverse) {
        (Err("AMBIGUOUS_MATCH"), _) | (_, Err("AMBIGUOUS_MATCH")) => Err("AMBIGUOUS_MATCH"),
        (Ok((direct, quality)), Ok((inverse, _))) => {
            if !same_local_fit(direct, inverse.inverse(), center, resolution) {
                return Err("DIRECTION_CONFLICT");
            }
            Ok((direct, quality, "source_to_via"))
        }
        (Ok((direct, quality)), Err("LOW_OVERLAP_OR_SCORE")) => {
            Ok((direct, quality, "source_to_via"))
        }
        (Err("LOW_OVERLAP_OR_SCORE"), Ok((inverse, quality))) => {
            Ok((inverse.inverse(), quality, "via_to_source"))
        }
        _ => Err("LOW_OVERLAP_OR_SCORE"),
    }
}

fn centroid(walls: &[Point]) -> Point {
    let count = walls.len() as f64;
    walls
        .iter()
        .fold((0., 0.), |(x, y), p| (x + p.0 / count, y + p.1 / count))
}

fn align_one_way(source: &Grid, target: &Grid, initial: Option<Pose>) -> Search {
    let walls = sample(&source.walls, 96);
    let free = sample(&source.free, 64);
    let source_seed = sample(&source.walls, 36);
    let target_seed = sample(&target.walls, 70);
    let bin = 3. * source.res.max(target.res);
    let mut candidates: Vec<(Pose, Quality)> = Vec::new();
    if let Some(initial) = initial {
        for degrees in [-8f64, -4., 0., 4., 8.] {
            for ix in -2..=2 {
                for iy in -2..=2 {
                    let t = Pose {
                        x_m: initial.x_m + ix as f64 * bin,
                        y_m: initial.y_m + iy as f64 * bin,
                        yaw_rad: angle(initial.yaw_rad + degrees.to_radians()),
                    };
                    candidates.push((t, assess(target, &walls, &free, t)));
                }
            }
        }
    } else {
        // Translation voting on occupied samples, followed by occupancy/free-space scoring.
        for k in 0..36 {
            let rot = Pose {
                yaw_rad: angle((k as f64 * 10.).to_radians()),
                ..Pose::default()
            };
            let mut votes: HashMap<(i64, i64), (usize, f64, f64)> = HashMap::new();
            for p in &source_seed {
                let (x, y) = rot.apply(p.0, p.1);
                for q in &target_seed {
                    let (dx, dy) = (q.0 - x, q.1 - y);
                    let entry = votes
                        .entry(((dx / bin).round() as i64, (dy / bin).round() as i64))
                        .or_default();
                    entry.0 += 1;
                    entry.1 += dx;
                    entry.2 += dy;
                }
            }
            let mut votes: Vec<_> = votes.into_iter().collect();
            votes.sort_by_key(|(key, v)| (std::cmp::Reverse(v.0), *key));
            for (_, v) in votes.into_iter().take(10) {
                let t = Pose {
                    x_m: v.1 / v.0 as f64,
                    y_m: v.2 / v.0 as f64,
                    ..rot
                };
                candidates.push((t, assess(target, &walls, &free, t)));
            }
        }
    }
    candidates.sort_by(|a, b| b.1.score.total_cmp(&a.1.score));
    let mut refined = Vec::new();
    // Rotate around the source centroid to avoid magnifying angular steps on offset maps.
    let center = centroid(&walls);
    for (mut t, mut q) in candidates.into_iter().take(18) {
        for (step, degrees) in [(bin, 4f64), (bin / 2., 2.), (bin / 4., 1.), (bin / 8., 0.5)] {
            let old = t;
            let c = old.apply(center.0, center.1);
            for a in -1..=1 {
                for x in -1..=1 {
                    for y in -1..=1 {
                        let mut test = Pose {
                            yaw_rad: angle(old.yaw_rad + a as f64 * degrees.to_radians()),
                            ..Pose::default()
                        };
                        let d = test.apply(center.0, center.1);
                        test.x_m = c.0 - d.0 + x as f64 * step;
                        test.y_m = c.1 - d.1 + y as f64 * step;
                        let quality = assess(target, &walls, &free, test);
                        if quality.score > q.score {
                            t = test;
                            q = quality
                        }
                    }
                }
            }
        }
        refined.push((t, assess(target, &source.walls, &source.free, t)));
    }
    refined.sort_by(|a, b| b.1.score.total_cmp(&a.1.score));
    let (best, q) = refined[0];
    // A supplied prior bounds the search, but still has to pass the same overlap test.
    let competitors = if meets_gate(q) {
        refined
            .into_iter()
            .skip(1)
            .filter(|(t, v)| v.score >= q.score - 0.035 && separate(best, *t, 4. * bin))
            .collect()
    } else {
        Vec::new()
    };
    Search {
        best: (best, q),
        competitors,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recheck_stays_near_the_selected_centroid_and_direction() {
        let selected = Pose {
            yaw_rad: 179.0_f64.to_radians(),
            ..Pose::default()
        };
        let nearby = Pose {
            yaw_rad: (-179.0_f64).to_radians(),
            ..selected
        };
        let translated = Pose {
            x_m: 0.21,
            ..selected
        };
        let other_basin = Pose {
            yaw_rad: 89.0_f64.to_radians(),
            ..selected
        };
        assert!(same_local_fit(selected, nearby, (1.0, 0.0), 0.1));
        assert!(!same_local_fit(selected, translated, (1.0, 0.0), 0.1));
        assert!(!same_local_fit(selected, other_basin, (1.0, 0.0), 0.1));
    }

    #[test]
    fn reject_directional_ambiguity_and_conflicts() {
        let direction = Ok((Pose::default(), Quality::default()));
        let center = (10.0, 5.0);
        let conflicting = Ok((
            Pose {
                x_m: 0.25,
                ..Pose::default()
            },
            Quality::default(),
        ));
        assert_eq!(
            select_direction(direction, conflicting, center, 0.1).unwrap_err(),
            "DIRECTION_CONFLICT"
        );
        assert_eq!(
            select_direction(direction, Err("AMBIGUOUS_MATCH"), center, 0.1).unwrap_err(),
            "AMBIGUOUS_MATCH"
        );
        assert_eq!(
            select_direction(
                Err("LOW_OVERLAP_OR_SCORE"),
                Err("LOW_OVERLAP_OR_SCORE"),
                center,
                0.1
            )
            .unwrap_err(),
            "LOW_OVERLAP_OR_SCORE"
        );
    }
}
