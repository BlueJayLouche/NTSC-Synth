//! P6 tests: the face's scene editor (tools, undo / redo, presets, JSON round trips), the face
//! size saved with the patch, quality while dragging (design C7) and the overlays.

use super::editor::*;
use super::module::{drag_reduce, face_size, face_size_of, Rf, DRAG_HOLD_S};
use super::physics::C0;
use super::scene_json::{examples, ChainJ, Data, SceneJ};
use super::trace_cpu::TraceParams;
use crate::patch::Module;
use std::sync::Arc;

const NO: Mods = Mods { shift: false, ctrl: false };
const SHIFT: Mods = Mods { shift: true, ctrl: false };
const CTRL: Mods = Mods { shift: false, ctrl: true };

fn ed(sc: SceneJ) -> Editor {
    let mut e = Editor::new(Data { v: 1, scene: sc, ..Default::default() });
    e.tol = 1.0;
    e.grid = 1.0;
    e.az_len = 8.0;
    e
}
fn empty() -> SceneJ {
    SceneJ::default()
}
/// The editor's data through JSON and back.
fn round(e: &Editor) -> Data {
    let (d, err) = Data::parse(&e.data.to_json());
    assert!(err.is_none(), "{err:?}");
    d
}
fn close(a: P, b: P) -> bool {
    dist(a, b) < 1e-9
}

#[test]
fn rf_editor_wall_tool_polyline_closed_15_degrees_and_snap() {
    let _cap = super::test_cap::Cap::new("rf_editor_wall_tool_polyline_closed_15_degrees_and_snap", 120.0);
    // click-click-double-click: a polyline of two walls
    let mut e = ed(empty());
    e.set_tool(Tool::Wall);
    e.click([10.0, 10.0], NO);
    e.click([30.0, 10.0], NO);
    e.click([30.0, 40.0], NO);
    e.double_click([30.0, 40.0], NO);
    let w = &e.scene().walls;
    assert_eq!(w.len(), 2);
    assert!(close(w[0].a, [10.0, 10.0]) && close(w[0].b, [30.0, 10.0]) && close(w[1].b, [30.0, 40.0]));
    assert_eq!((w[0].mat.as_str(), w[0].t), (WALL_MAT, WALL_T));
    assert!(e.draft.is_empty() && e.dirty);
    assert_eq!(e.sel, Some(Sel { kind: Kind::Wall, i: 1 }));
    // a closed loop: clicking the first point again (within the tolerance)
    let mut e = ed(empty());
    e.set_tool(Tool::Wall);
    for p in [[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.3, 0.2]] {
        e.click(p, NO);
    }
    let w = &e.scene().walls;
    assert_eq!(w.len(), 3, "triangle closed on its first point");
    assert!(close(w[2].b, [0.0, 0.0]));
    // Shift: 15° steps from the last point (same length)
    let mut e = ed(empty());
    e.set_tool(Tool::Wall);
    e.click([0.0, 0.0], NO);
    e.click([10.0, 1.0], SHIFT);
    e.click([10.0, 9.0], SHIFT);
    e.key(Key::Enter);
    let w = &e.scene().walls;
    assert!(az_of([0.0, 0.0], w[0].b).abs() < 1e-9 && (dist([0.0; 2], w[0].b) - 101f64.sqrt()).abs() < 1e-9, "{:?}", w[0].b);
    assert!((az_of(w[1].a, w[1].b) - 90.0).abs() < 1e-9, "{:?}", w[1]);
    // Ctrl: onto an existing vertex within the tolerance, else the grid
    let mut e = ed(empty());
    e.data.scene.walls.push(super::scene_json::WallJ { id: 1, a: [5.3, 5.7], b: [50.0, 5.7], mat: "brick".into(), t: 0.1, extra: Default::default() });
    e.set_tool(Tool::Wall);
    e.click([5.0, 5.0], CTRL);
    e.click([20.4, 30.6], CTRL);
    e.key(Key::Enter);
    let w = &e.scene().walls[1];
    assert!(close(w.a, [5.3, 5.7]) && close(w.b, [20.0, 31.0]), "{:?}", w);
    // Backspace drops the last point, Esc cancels
    let mut e = ed(empty());
    e.set_tool(Tool::Wall);
    e.click([0.0, 0.0], NO);
    e.click([5.0, 0.0], NO);
    e.key(Key::Backspace);
    assert_eq!(e.draft.len(), 1);
    e.key(Key::Escape);
    assert!(e.draft.is_empty() && e.scene().walls.is_empty() && !e.hist.can_undo());
}

#[test]
fn rf_editor_building_block_region_tools() {
    let _cap = super::test_cap::Cap::new("rf_editor_building_block_region_tools", 120.0);
    // building by a drag: four walls, corners shared exactly (a closed loop)
    let mut e = ed(empty());
    e.set_tool(Tool::Building);
    e.press([10.0, 10.0], NO);
    e.drag([25.0, 12.0], NO);
    e.release([40.0, 30.0], NO);
    let w = &e.scene().walls;
    assert_eq!(w.len(), 4);
    for k in 0..4 {
        assert!(close(w[k].b, w[(k + 1) % 4].a), "corner {k} shared");
        assert_eq!(w[k].t, BUILDING_T);
    }
    let xs: Vec<f64> = w.iter().map(|w| w.a[0]).collect();
    assert!(xs.contains(&10.0) && xs.contains(&40.0));
    // click-click with Shift: a square
    let mut e = ed(empty());
    e.set_tool(Tool::Building);
    e.click([0.0, 0.0], NO);
    e.click([10.0, 4.0], SHIFT);
    let w = &e.scene().walls;
    assert_eq!(w.len(), 4);
    assert!(close(w[1].a, [10.0, 0.0]) && close(w[2].a, [10.0, 10.0]));
    // a degenerate rectangle makes nothing
    let mut e = ed(empty());
    e.set_tool(Tool::Building);
    e.click([0.0, 0.0], NO);
    e.click([10.0, 0.0], NO);
    assert!(e.scene().walls.is_empty());
    // block: corners, closed with Enter; region: closed on its first point
    let mut e = ed(empty());
    e.set_tool(Tool::Block);
    for p in [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [5.0, 4.0], [0.0, 10.0]] {
        e.click(p, NO);
    }
    e.key(Key::Enter);
    assert_eq!(e.scene().blocks.len(), 1);
    assert_eq!(e.scene().blocks[0].poly.len(), 5);
    assert_eq!(e.scene().blocks[0].mat, BLOCK_MAT);
    e.set_tool(Tool::Region);
    for p in [[20.0, 0.0], [30.0, 0.0], [25.0, 8.0], [20.2, 0.1]] {
        e.click(p, NO);
    }
    assert_eq!(e.scene().regions.len(), 1);
    assert_eq!(e.scene().regions[0].poly.len(), 3);
    assert_eq!(e.scene().regions[0].db_m, REGION_DB_M);
    // two points are no polygon
    e.set_tool(Tool::Block);
    e.click([50.0, 0.0], NO);
    e.click([60.0, 0.0], NO);
    e.key(Key::Enter);
    assert_eq!(e.scene().blocks.len(), 1);
}

#[test]
fn rf_editor_antenna_and_reflector_tools() {
    let _cap = super::test_cap::Cap::new("rf_editor_antenna_and_reflector_tools", 120.0);
    let mut e = ed(empty());
    // TX by a click: dipole on Video 1, 20 dBm, azimuth 0
    e.set_tool(Tool::Tx);
    e.click([10.0, 20.0], NO);
    let a = &e.scene().ants[0];
    assert!(a.is_tx() && a.kind == "dipole" && a.feed == "v1" && a.dbm == 20.0 && a.az == 0.0);
    // TX placed and aimed by a drag: azimuth towards the pointer, Shift → 15° steps
    e.press([50.0, 50.0], NO);
    e.drag([50.0, 60.0], NO);
    e.release([50.0, 60.0], NO);
    assert!((e.scene().ants[1].az - 90.0).abs() < 1e-9);
    e.press([0.0, 0.0], NO);
    e.drag([10.0, 4.0], SHIFT);
    e.release([10.0, 4.0], SHIFT);
    assert!((e.scene().ants[2].az - 15.0).abs() < 1e-9, "{}", e.scene().ants[2].az);
    // probes take the first free jack
    e.set_tool(Tool::Probe);
    for k in 0..5 {
        e.click([100.0 + k as f64 * 5.0, 0.0], NO);
    }
    let outs: Vec<u32> = e.scene().ants.iter().filter(|a| !a.is_tx()).map(|a| a.out).collect();
    assert_eq!(outs, vec![1, 2, 3, 4, 1]);
    // ids are unique
    let mut ids: Vec<u32> = e.scene().ants.iter().map(|a| a.id).collect();
    ids.dedup();
    assert_eq!(ids.len(), e.scene().ants.len());
    // parabola: vertex at the press, axis towards the drag; generator parameters stored
    e.set_tool(Tool::Parabola);
    e.press([200.0, 100.0], NO);
    e.drag([200.0, 80.0], NO);
    e.release([200.0, 80.0], NO);
    let c = e.scene().chains[0].clone();
    assert_eq!((c.shape.as_str(), c.pos, c.aperture, c.focal, c.facets, c.mat.as_str()), ("parabola", [200.0, 100.0], DISH_APERTURE, DISH_FOCAL, 0, "metal"));
    assert!((c.az + 90.0).abs() < 1e-9);
    // its facets: λ/16 rule at the band top, concave side towards −y (the axis)
    let pts = chain_pts(&c, super::scene_json::DEFAULT_F_TOP);
    assert!(pts.len() >= 3);
    assert!(pts.iter().all(|q| q[1] <= 100.0 + 1e-9), "rims lie on the axis side");
    let mut warn = Vec::new();
    let _ = c.points(super::scene_json::DEFAULT_F_TOP, &mut warn);
    assert!(warn.is_empty());
    // fewer facets than the rule: the generator's warning
    let few = ChainJ { facets: 2, ..c.clone() };
    let mut warn = Vec::new();
    let _ = few.points(super::scene_json::DEFAULT_F_TOP, &mut warn);
    assert!(warn.iter().any(|w| w.contains("λ/16")), "{warn:?}");
    // arc
    e.set_tool(Tool::Arc);
    e.click([300.0, 0.0], NO);
    let c = &e.scene().chains[1];
    assert_eq!((c.shape.as_str(), c.radius), ("arc", ARC_RADIUS));
    // editable after placing: the axis handle turns it, the vertex handle moves it
    e.set_tool(Tool::Select);
    e.sel = Some(Sel { kind: Kind::Chain, i: 0 });
    let h = az_handle(e.scene(), Sel { kind: Kind::Chain, i: 0 }, e.az_len).unwrap();
    assert!(close(h, [200.0, 92.0]));
    e.press(h, NO);
    e.drag([210.0, 100.0], NO);
    e.release([210.0, 100.0], NO);
    assert!(e.scene().chains[0].az.abs() < 1e-9, "turned to +x");
    e.press([200.0, 100.0], NO);
    e.drag([205.0, 103.0], NO);
    e.release([205.0, 103.0], NO);
    assert!(close(e.scene().chains[0].pos, [205.0, 103.0]));
}

#[test]
fn rf_editor_select_move_fine_snap_and_corners() {
    let _cap = super::test_cap::Cap::new("rf_editor_select_move_fine_snap_and_corners", 120.0);
    let mut sc = empty();
    add_building(&mut sc, [0.0, 0.0], [20.0, 10.0], "concrete", 0.25);
    add_antenna(&mut sc, true, [50.0, 50.0], 0.0);
    let mut e = ed(sc);
    // dragging a corner moves the corner of both walls joined there
    e.press([20.0, 10.0], NO);
    e.drag([23.0, 12.0], NO);
    e.release([23.0, 12.0], NO);
    let w = &e.scene().walls;
    let at = |p: P| w.iter().flat_map(|w| [w.a, w.b]).filter(|q| close(*q, p)).count();
    assert_eq!(at([23.0, 12.0]), 2, "{w:?}");
    assert_eq!(at([20.0, 10.0]), 0);
    // a wall's body: both ends move; Shift: 1/10 of the pointer's movement
    let before = e.scene().walls[0].clone();
    let mid = [(before.a[0] + before.b[0]) * 0.5, (before.a[1] + before.b[1]) * 0.5];
    e.press(mid, NO);
    e.drag([mid[0], mid[1] - 10.0], SHIFT);
    e.release([mid[0], mid[1] - 10.0], SHIFT);
    let w0 = &e.scene().walls[0];
    assert!((w0.a[1] - (before.a[1] - 1.0)).abs() < 1e-9 && (w0.b[1] - (before.b[1] - 1.0)).abs() < 1e-9);
    // Ctrl: the antenna onto the grid
    e.press([50.0, 50.0], NO);
    e.drag([53.4, 47.7], CTRL);
    e.release([53.4, 47.7], CTRL);
    assert!(close(e.scene().ants[0].pos, [53.0, 48.0]));
    assert_eq!(e.sel, Some(Sel { kind: Kind::Ant, i: 0 }));
    // Esc during a drag: back to where it started, no undo step left
    let n = e.hist.len().0;
    e.press([53.0, 48.0], NO);
    e.drag([80.0, 80.0], NO);
    assert!(e.dragging());
    e.key(Key::Escape);
    assert!(close(e.scene().ants[0].pos, [53.0, 48.0]) && e.hist.len().0 == n);
    // a directional antenna: its azimuth handle; Ctrl: 15° steps
    e.data.scene.ants[0].kind = "yagi".into();
    let h = az_handle(e.scene(), Sel { kind: Kind::Ant, i: 0 }, e.az_len).unwrap();
    e.press(h, NO);
    e.drag([53.0 + 10.0, 48.0 + 3.0], CTRL);
    e.release([63.0, 51.0], CTRL);
    assert!((e.scene().ants[0].az - 15.0).abs() < 1e-9);
    // a click on nothing deselects; Delete key deletes the selection
    e.click([500.0, 500.0], NO);
    assert_eq!(e.sel, None);
    e.click([53.0, 48.0], NO);
    e.key(Key::Delete);
    assert!(e.scene().ants.is_empty());
    // delete tool
    e.set_tool(Tool::Delete);
    e.click(e.scene().walls[0].a, NO);
    assert_eq!(e.scene().walls.len(), 3);
}

#[test]
fn rf_editor_pick_priorities() {
    let _cap = super::test_cap::Cap::new("rf_editor_pick_priorities", 120.0);
    let mut sc = empty();
    // a park (region) with a building (block) inside and a wall through, an antenna on the wall
    sc.regions.push(super::scene_json::RegionJ { id: 1, poly: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 100.0], [0.0, 100.0]], db_m: 0.05, extra: Default::default() });
    sc.blocks.push(super::scene_json::BlockJ { id: 2, poly: vec![[40.0, 40.0], [60.0, 40.0], [60.0, 60.0], [40.0, 60.0]], mat: "brick".into(), extra: Default::default() });
    sc.walls.push(super::scene_json::WallJ { id: 3, a: [10.0, 20.0], b: [90.0, 20.0], mat: "glass".into(), t: 0.1, extra: Default::default() });
    add_antenna(&mut sc, false, [30.0, 20.0], 0.0);
    let f = super::scene_json::DEFAULT_F_TOP;
    let k = |p: P| pick(&sc, p, 1.0, f, None, 8.0).map(|h| (h.sel.kind, h.handle));
    assert_eq!(k([30.2, 20.1]), Some((Kind::Ant, Handle::Body)), "antenna over the wall");
    assert_eq!(k([50.0, 20.3]), Some((Kind::Wall, Handle::Body)));
    assert_eq!(k([10.2, 20.0]), Some((Kind::Wall, Handle::Vertex(0))));
    assert_eq!(k([50.0, 50.0]), Some((Kind::Block, Handle::Body)), "the smaller polygon");
    assert_eq!(k([60.3, 60.0]), Some((Kind::Block, Handle::Vertex(2))));
    assert_eq!(k([80.0, 80.0]), Some((Kind::Region, Handle::Body)));
    assert_eq!(k([150.0, 80.0]), None);
    // the selected object's handles first (a yagi's azimuth handle over the wall)
    sc.ants[0].kind = "yagi".into();
    let s = Sel { kind: Kind::Ant, i: 0 };
    assert_eq!(pick(&sc, [38.0, 20.0], 1.0, f, Some(s), 8.0).map(|h| h.handle), Some(Handle::Az));
    assert_eq!(pick(&sc, [38.0, 20.0], 1.0, f, None, 8.0).map(|h| h.sel.kind), Some(Kind::Wall));
}

#[test]
fn rf_editor_measure() {
    let _cap = super::test_cap::Cap::new("rf_editor_measure", 120.0);
    let mut e = ed(empty());
    e.set_tool(Tool::Measure);
    // TX (0, 0) → a wall point (50, 50) → probe (100, 0): the ghost's excess over the direct path
    e.click([0.0, 0.0], NO);
    e.click([50.0, 50.0], NO);
    e.click([100.0, 0.0], NO);
    e.key(Key::Enter);
    let f = 61.25e6;
    let m = measure(&e.meas, f).unwrap();
    let l = 2.0 * 50.0 * 2f64.sqrt();
    assert!((m.len - l).abs() < 1e-9 && (m.direct - 100.0).abs() < 1e-9);
    assert!((m.ns - l / C0 * 1e9).abs() < 1e-9 && (m.excess_ns - (l - 100.0) / C0 * 1e9).abs() < 1e-9);
    assert!((m.excess_lam - (l - 100.0) * f / C0).abs() < 1e-9);
    // 100 m is 333.6 ns, 20.43 λ at 61.25 MHz
    let d = measure(&[[0.0, 0.0], [100.0, 0.0]], f).unwrap();
    assert!((d.ns - 333.564).abs() < 1e-3 && (d.lam - 20.431).abs() < 1e-3, "{d:?}");
    // the next click starts a new measurement; Esc clears it; nothing in the scene
    e.click([5.0, 5.0], NO);
    assert_eq!(e.meas.len(), 1);
    e.key(Key::Escape);
    assert!(e.meas.is_empty() && *e.scene() == empty() && !e.hist.can_undo());
}

#[test]
fn rf_editor_undo_redo_sequences() {
    let _cap = super::test_cap::Cap::new("rf_editor_undo_redo_sequences", 120.0);
    let mut e = ed(examples()[0].1.clone());
    let s0 = e.scene().clone();
    let mut states = vec![s0.clone()];
    // a chain of edits of every kind
    e.set_tool(Tool::Wall);
    e.click([0.0, 0.0], NO);
    e.click([10.0, 0.0], NO);
    e.key(Key::Enter);
    states.push(e.scene().clone());
    e.set_tool(Tool::Building);
    e.click([20.0, 20.0], NO);
    e.click([40.0, 30.0], NO);
    states.push(e.scene().clone());
    e.set_tool(Tool::Tx);
    e.click([5.0, 5.0], NO);
    states.push(e.scene().clone());
    e.set_tool(Tool::Parabola);
    e.click([100.0, 80.0], NO);
    states.push(e.scene().clone());
    e.set_tool(Tool::Select);
    e.press([5.0, 5.0], NO);
    e.drag([8.0, 9.0], NO);
    e.drag([9.0, 9.0], NO);
    e.release([9.0, 9.0], NO);
    states.push(e.scene().clone());
    e.key(Key::Delete);
    states.push(e.scene().clone());
    // a property edit coalesced: three changes of one field within 1 s = one step
    let before = e.scene().clone();
    e.data.scene.walls[0].t = 0.3;
    e.edited(7, &before, 10.0);
    let b2 = e.scene().clone();
    e.data.scene.walls[0].t = 0.4;
    e.edited(7, &b2, 10.5);
    let b3 = e.scene().clone();
    e.data.scene.walls[0].t = 0.5;
    e.edited(7, &b3, 11.2);
    states.push(e.scene().clone());
    assert_eq!(e.hist.len().0, states.len() - 1);
    // undo all the way, redo all the way
    for k in (0..states.len() - 1).rev() {
        e.key(Key::Undo);
        assert_eq!(*e.scene(), states[k], "undo to state {k}");
    }
    e.key(Key::Undo);
    assert_eq!(*e.scene(), s0, "nothing more to undo");
    for k in 1..states.len() {
        e.key(Key::Redo);
        assert_eq!(*e.scene(), states[k], "redo to state {k}");
    }
    // undo two, a new edit drops the redo branch
    e.key(Key::Undo);
    e.key(Key::Undo);
    assert!(e.hist.can_redo());
    e.set_tool(Tool::Probe);
    e.click([1.0, 1.0], NO);
    assert!(!e.hist.can_redo());
    e.key(Key::Undo);
    assert_eq!(*e.scene(), states[states.len() - 3]);
    // a field edited again after more than 1 s is its own step
    let n = e.hist.len().0;
    let before = e.scene().clone();
    e.data.scene.walls[0].t = 0.7;
    e.edited(7, &before, 20.0);
    let b = e.scene().clone();
    e.data.scene.walls[0].t = 0.8;
    e.edited(7, &b, 21.5);
    assert_eq!(e.hist.len().0, n + 2);
    // an unchanged scene is no step; the history is capped
    let b = e.scene().clone();
    e.edited(8, &b, 30.0);
    assert_eq!(e.hist.len().0, n + 2);
    let mut h = History::default();
    for _ in 0..HIST_CAP + 50 {
        h.push(&s0);
    }
    assert_eq!(h.len().0, HIST_CAP);
    // undo leaves no dangling selection
    let mut e = ed(empty());
    e.set_tool(Tool::Tx);
    e.click([1.0, 1.0], NO);
    assert!(e.sel.is_some());
    e.key(Key::Undo);
    assert_eq!(e.sel, None);
}

#[test]
fn rf_editor_scene_json_round_trip_through_edits() {
    let _cap = super::test_cap::Cap::new("rf_editor_scene_json_round_trip_through_edits", 120.0);
    // unknown fields at every level (a later version's) survive every editor operation
    let raw = r#"{"v": 1, "future_top": [1, 2], "scene": {"world": {"w": 300, "h": 200, "unit": "m"}, "walls": [{"id": 1, "a": [10, 10], "b": [60, 10], "mat": "brick", "t": 0.3, "rough": 0.02}], "blocks": [{"id": 2, "poly": [[100, 100], [120, 100], [120, 130]], "mat": "concrete", "layer": 3}], "regions": [{"id": 3, "poly": [[0, 100], [40, 100], [40, 150], [0, 150]], "db_m": 0.04, "season": "summer"}], "ants": [{"id": 4, "role": "tx", "type": "yagi", "pos": [20, 50], "az": 10, "p": {"n": 6, "future_p": 1}, "feed": "a2", "dbm": 30, "mast_m": 12}], "chains": [{"id": 5, "shape": "parabola", "pos": [200, 100], "az": 180, "aperture": 25, "focal": 10, "finish": "mesh"}], "weather": "fog"}}"#;
    let (d0, err) = Data::parse(raw);
    assert!(err.is_none());
    let mut e = Editor::new(d0.clone());
    e.tol = 1.0;
    // JSON → editor → JSON unchanged
    assert_eq!(round(&e), d0);
    // a chain of edits, after each one the data round-trips exactly and keeps the unknowns
    let check = |e: &Editor, what: &str| {
        let d = round(e);
        assert_eq!(d, e.data, "round trip after {what}");
        let j = e.data.to_json();
        for k in ["future_top", "weather", "\"unit\"", "rough", "layer", "season", "future_p", "mast_m", "finish"] {
            assert!(j.contains(k), "{k} lost after {what}");
        }
    };
    let ops: Vec<(&str, Box<dyn Fn(&mut Editor)>)> = vec![
        ("wall polyline", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Wall);
            e.click([0.0, 0.0], NO);
            e.click([5.0, 5.0], NO);
            e.click([5.0, 20.0], NO);
            e.key(Key::Enter);
        })),
        ("building", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Building);
            e.press([150.0, 150.0], NO);
            e.release([170.0, 190.0], NO);
        })),
        ("block", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Block);
            for p in [[250.0, 10.0], [260.0, 10.0], [255.0, 20.0]] {
                e.click(p, NO);
            }
            e.key(Key::Enter);
        })),
        ("region", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Region);
            for p in [[250.0, 50.0], [280.0, 50.0], [280.0, 80.0], [250.0, 80.0]] {
                e.click(p, NO);
            }
            e.double_click([250.0, 80.0], NO);
        })),
        ("tx", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Tx);
            e.click([30.0, 30.0], NO);
        })),
        ("probe aimed", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Probe);
            e.press([90.0, 90.0], NO);
            e.drag([80.0, 90.0], NO);
            e.release([80.0, 90.0], NO);
        })),
        ("parabola", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Parabola);
            e.click([220.0, 40.0], NO);
        })),
        ("arc", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Arc);
            e.click([240.0, 140.0], NO);
        })),
        ("move the yagi", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Select);
            e.press([20.0, 50.0], NO);
            e.drag([25.0, 55.0], NO);
            e.release([25.0, 55.0], NO);
        })),
        ("move a wall end", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Select);
            e.press([60.0, 10.0], NO);
            e.drag([65.0, 12.0], CTRL);
            e.release([65.0, 12.0], CTRL);
        })),
        ("move the block", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Select);
            e.press([115.0, 105.0], NO);
            e.drag([118.0, 109.0], NO);
            e.release([118.0, 109.0], NO);
        })),
        ("turn the dish", Box::new(|e: &mut Editor| {
            e.sel = Some(Sel { kind: Kind::Chain, i: 0 });
            set_az(&mut e.data.scene, Sel { kind: Kind::Chain, i: 0 }, 135.0);
        })),
        ("delete the new TX", Box::new(|e: &mut Editor| {
            e.set_tool(Tool::Delete);
            e.click([30.0, 30.0], NO);
        })),
        ("undo", Box::new(|e: &mut Editor| e.key(Key::Undo))),
        ("redo", Box::new(|e: &mut Editor| e.key(Key::Redo))),
        ("save preset", Box::new(|e: &mut Editor| {
            e.save_preset("mine");
        })),
        ("load example", Box::new(|e: &mut Editor| {
            e.load_example(4);
        })),
        ("load preset", Box::new(|e: &mut Editor| {
            e.load_preset(0);
        })),
    ];
    for (what, op) in &ops {
        op(&mut e);
        check(&e, what);
    }
    // what the chain made (checked on the loaded preset = the scene before "load example")
    let sc = e.scene();
    assert_eq!(sc.walls.len(), 1 + 2 + 4);
    assert_eq!((sc.blocks.len(), sc.regions.len(), sc.chains.len()), (2, 2, 3));
    assert_eq!(sc.ants.len(), 2, "yagi + probe (the new TX deleted)");
    assert!(close(sc.ants[0].pos, [25.0, 55.0]) && close(sc.walls[0].b, [65.0, 12.0]));
    assert!((sc.chains[0].az - 135.0).abs() < 1e-9 && sc.chains[0].extra.contains_key("finish"));
    assert!(close(sc.blocks[0].poly[0], [103.0, 104.0]));
    // the example scenes all round-trip through the editor
    for (k, (name, sc)) in examples().into_iter().enumerate() {
        let mut e = ed(SceneJ::default());
        assert!(e.load_example(k));
        assert_eq!(*e.scene(), sc, "{name}");
        assert_eq!(round(&e).scene, sc, "{name}");
    }
}

#[test]
fn rf_editor_preset_load_with_unknown_fields() {
    let _cap = super::test_cap::Cap::new("rf_editor_preset_load_with_unknown_fields", 120.0);
    // a preset written by a later version: unknown fields on the preset, its scene and objects
    let raw = r#"{"v": 2, "scene": {}, "cur": 0, "presets": [{"name": "Later", "author": "v0.9.9", "scene": {"world": {"w": 400, "h": 300}, "walls": [{"id": 1, "a": [0, 0], "b": [10, 0], "mat": "unobtainium", "t": 0.2, "grain": 1}], "ants": [{"id": 2, "role": "rx", "type": "helix", "pos": [5, 5], "out": 3}], "terrain": {"kind": "hills"}}}]}"#;
    let (d, err) = Data::parse(raw);
    assert!(err.is_none(), "{err:?}");
    let mut e = Editor::new(d);
    assert!(e.load_preset(0));
    let sc = e.scene();
    assert_eq!((sc.world.w, sc.walls.len(), sc.ants[0].out), (400.0, 1, 3));
    assert!(sc.extra.contains_key("terrain") && sc.walls[0].extra.contains_key("grain"));
    // unknown material / antenna type: warnings, not failures
    let mut w = Vec::new();
    let _ = sc.geometry(&mut w);
    assert!(w.iter().any(|m| m.contains("unobtainium")), "{w:?}");
    assert!(sc.ants[0].antenna(80e6).is_err());
    // saved back: everything kept, the preset's own unknowns too
    let j = e.data.to_json();
    for k in ["terrain", "grain", "unobtainium", "helix", "author", "\"v\":2"] {
        assert!(j.contains(k), "{k} lost: {j}");
    }
    // save as a new preset, replace by name, delete
    let k = e.save_preset("Mine");
    assert_eq!((k, e.data.presets.len(), e.data.cur), (1, 2, 1));
    e.data.scene.world.w = 500.0;
    assert_eq!(e.save_preset("Mine"), 1);
    assert_eq!(e.data.presets[1].scene.world.w, 500.0);
    e.delete_preset(0);
    assert_eq!((e.data.presets.len(), e.data.presets[0].name.as_str()), (1, "Mine"));
    // an empty name gets one
    let k = e.save_preset("  ");
    assert_eq!(e.data.presets[k].name, "Scene 2");
}

#[test]
fn rf_face_size_saved_and_restored() {
    let _cap = super::test_cap::Cap::new("rf_face_size_saved_and_restored", 120.0);
    use crate::standard::{Standard, System};
    let std = Standard::new(System::NtscM);
    let mut patch = crate::patch::Patch::default();
    let id = patch.add("rf_field", [0.0, 0.0], &std).unwrap();
    // default: the Display size choice (Medium)
    let n = patch.node_mut(id).unwrap();
    assert_eq!(face_size_of(&n.params), face_size(1));
    // resized with the handle: saved with the patch and back
    n.params.set("face_w", 1234.0);
    n.params.set("face_h", 777.0);
    let j = crate::preset::patch_to_json(&patch);
    let p2 = crate::preset::patch_from_json(&j, &std);
    let n2 = p2.nodes.iter().find(|n| n.id == id).unwrap();
    assert_eq!(face_size_of(&n2.params), [1234.0, 777.0]);
    // limits; 0 = back to the choice
    let mut p = n2.params.clone();
    p.set("face_w", 100.0);
    assert_eq!(face_size_of(&p)[0], super::module::FACE_MIN[0]);
    p.set("face_w", 0.0);
    p.set("size", 3.0);
    assert_eq!(face_size_of(&p), face_size(3));
    // an old patch (no face keys) loads at its size choice
    let old = serde_json::json!({"nodes": [{"id": 1, "kind": "rf_field", "params": {"size": 2.0}, "pos": [0, 0], "data": ""}], "cables": []});
    let p3 = crate::preset::patch_from_json(&old, &std);
    assert_eq!(face_size_of(&p3.nodes[0].params), face_size(2));
}

#[test]
fn rf_drag_quality_settings() {
    let _cap = super::test_cap::Cap::new("rf_drag_quality_settings", 120.0);
    // design C7: 0.25 → rays / 4, depth ≤ 3 (reflections ≤ 3, transmissions ≤ 2); the heatmap
    // √q (half resolution) in the module
    let mut tp = TraceParams { rays_log2: 16, max_refl: 6, max_trans: 4, diff_rays_log2: 11, po_rays_log2: 9, ..TraceParams::default() };
    let (mut cr, mut cf) = (12u32, 4u32);
    assert!(drag_reduce(&mut tp, &mut cr, &mut cf, 0.25));
    assert_eq!((tp.rays_log2, tp.max_refl, tp.max_trans, tp.diff_rays_log2, tp.po_rays_log2, cr, cf), (14, 3, 2, 9, 7, 10, 3));
    // q = 1: nothing reduced
    let mut tp2 = TraceParams { rays_log2: 16, max_refl: 6, max_trans: 4, ..TraceParams::default() };
    let (mut cr, mut cf) = (12u32, 4u32);
    assert!(!drag_reduce(&mut tp2, &mut cr, &mut cf, 1.0));
    assert_eq!((tp2.rays_log2, tp2.max_refl, tp2.max_trans, cr, cf), (16, 6, 4, 12, 4));
    // floors
    let mut tp3 = TraceParams { rays_log2: 10, diff_rays_log2: 8, po_rays_log2: 6, ..TraceParams::default() };
    let (mut cr, mut cf) = (8u32, 1u32);
    drag_reduce(&mut tp3, &mut cr, &mut cf, 0.05);
    assert_eq!((tp3.rays_log2, tp3.diff_rays_log2, tp3.po_rays_log2, cr, cf), (8, 6, 6, 8, 1));
    assert!((DRAG_HOLD_S - 0.3).abs() < 1e-12);
    // the drag mark: not written when 0; a change of the mark alone is no new scene
    let d = Data { v: 1, scene: examples()[1].1.clone(), ..Default::default() };
    assert!(!d.to_json().contains("drag_t"));
    let mut m = Rf::new(&crate::standard::Standard::new(crate::standard::System::NtscM));
    m.set_data(&d.to_json());
    let v0 = m.scene_version();
    m.set_data(&Data { drag_t: now_unix(), ..d.clone() }.to_json());
    assert_eq!(m.scene_version(), v0, "drag mark only: no re-trace");
    let mut d2 = d.clone();
    d2.scene.ants[0].pos[0] += 1.0;
    m.set_data(&d2.to_json());
    assert_eq!(m.scene_version(), v0 + 1);
}

#[test]
fn rf_overlay_paths_h_and_profile() {
    let _cap = super::test_cap::Cap::new("rf_overlay_paths_h_and_profile", 120.0);
    use super::channel::{Band, TimeLimit};
    use super::worker::{compute_once, Job, OV_H};
    // the metal wall: direct path + the wall's reflection (−8.5 dB at +1 µs)
    // (an isotropic TX: a dipole's mismatch towards the band edges lowers the band-limited
    // impulse below the centre frequency's path power — 4.5 dB here, physics, not the overlay)
    let mut sc = examples().into_iter().find(|e| e.0.starts_with("Metal wall")).unwrap().1;
    sc.ants[0].kind = "isotropic".into();
    let band = Band::from_start(54e6, 3.0 * 14_318_181.8);
    let tp = TraceParams { rays_log2: 12, max_refl: 4, f_ref: band.fc, ..TraceParams::default() };
    let job = Job { version: 3, scene: Arc::new(sc.clone()), band, tp, tracer: 3, cpu_rays_log2: 12, cpu_refl: 4, tl: TimeLimit::default(), cal_m: 100.0, env: 0, feed_hz: [band.fc; 8], reduced: true, sync: true, cpu_cap: 0.25 };
    let set = compute_once(&job);
    assert!(set.stats.reduced);
    let ov = &set.ov;
    assert_eq!(ov.version, 3);
    assert_eq!(ov.pairs.len(), 1);
    let p = &ov.pairs[0];
    assert_eq!((p.tx_id, p.rx_id, p.dbm), (1, 2, true));
    assert!(p.n_paths >= 2 && p.paths.len() == p.n_paths.min(super::worker::OV_PATHS));
    // strongest first: the direct path (50 m, 166.8 ns), then the reflection (350 m)
    let d = &p.paths[0];
    assert!((d.ns as f64 - 50.0 / C0 * 1e9).abs() < 0.01, "{}", d.ns);
    assert_eq!((d.n_refl, d.pts.len()), (0, 2));
    let r = p.paths.iter().find(|q| q.n_refl == 1).unwrap();
    assert!((r.ns as f64 - 350.0 / C0 * 1e9).abs() < 0.01 && r.pts.len() == 3);
    assert!((r.pts[1][0] - 220.0).abs() < 1e-3, "reflection point on the wall");
    // levels: the direct path is free space at 50 m (20 dBm TX, calibration 100 m: 3D Friis at
    // 100 m, +3.01 dB at half the distance in 2D); the reflection √(50/350) of it in amplitude
    let lam = C0 / band.fc;
    let friis100 = 20.0 + 20.0 * (lam / (4.0 * std::f64::consts::PI * 100.0)).log10();
    assert!((d.dbm as f64 - (friis100 + 10.0 * 2f64.log10())).abs() < 0.05, "{} vs {}", d.dbm, friis100 + 3.01);
    assert!(((d.dbm - r.dbm) as f64 - 10.0 * (350.0f64 / 50.0).log10()).abs() < 0.5, "{} {}", d.dbm, r.dbm);
    // |H(f)| across the band: OV_H points; near the centre (±3.4 MHz: the dipole matched) the
    // two-ray ripple (period 1/Δτ = 1 MHz) between the sum and the difference of the two paths
    assert_eq!(p.h_db.len(), OV_H);
    let (hi, lo) = p.h_db[OV_H / 2 - 40..OV_H / 2 + 40].iter().fold((f32::MIN, f32::MAX), |a, &v| (a.0.max(v), a.1.min(v)));
    let (a1, a2) = (10f64.powf(d.dbm as f64 / 20.0), 10f64.powf(r.dbm as f64 / 20.0));
    assert!((hi as f64 - 20.0 * (a1 + a2).log10()).abs() < 1.0, "peak {hi}");
    assert!((lo as f64 - 20.0 * (a1 - a2).log10()).abs() < 2.0, "dip {lo}");
    // power-delay profile: peaks at the two delays (band samples from t = 0)
    let fs = band.fs;
    let k = |ns: f32| (ns as f64 * 1e-9 * fs).round() as usize;
    let peak = |c: usize| (c.saturating_sub(2)..=c + 2).map(|i| p.pdp_db[i]).fold(f32::MIN, f32::max);
    assert!((peak(k(d.ns)) - d.dbm).abs() < 1.5, "{} {}", peak(k(d.ns)), d.dbm);
    assert!((peak(k(r.ns)) - r.dbm).abs() < 1.5);
    assert!(p.pdp_db[(k(d.ns) + k(r.ns)) / 2] < r.dbm - 15.0, "nothing between the two paths");
}

#[test]
fn rf_editor_triangulate_and_steps() {
    let _cap = super::test_cap::Cap::new("rf_editor_triangulate_and_steps", 120.0);
    // an L-shaped (concave) block: the triangles cover its area exactly
    let l = [[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [10.0, 10.0], [10.0, 20.0], [0.0, 20.0]];
    for poly in [l.to_vec(), l.iter().rev().copied().collect::<Vec<_>>()] {
        let t = triangulate(&poly);
        assert_eq!(t.len(), 4);
        let area: f64 = t.iter().map(|&[a, b, c]| 0.5 * ((poly[b][0] - poly[a][0]) * (poly[c][1] - poly[a][1]) - (poly[b][1] - poly[a][1]) * (poly[c][0] - poly[a][0])).abs()).sum();
        assert!((area - 300.0).abs() < 1e-9, "{area}");
    }
    assert_eq!(nice_step(3.0), 5.0);
    assert_eq!(nice_step(12.0), 20.0);
    assert_eq!(nice_step(0.4), 0.5);
    assert_eq!(nice_step(100.0), 100.0);
    let q = step15([0.0, 0.0], [10.0, 9.0]);
    assert!((az_of([0.0, 0.0], q) - 45.0).abs() < 1e-9 && (dist([0.0; 2], q) - 181f64.sqrt()).abs() < 1e-9);
    assert_eq!(Tool::from_key('w'), Some(Tool::Wall));
    assert_eq!(Tool::ALL.iter().map(|t| t.key()).collect::<std::collections::HashSet<_>>().len(), Tool::ALL.len());
}

/// Drag update rate on the CPU tracer (design C7: 10–20 updates per second while dragging):
/// per example, the channel update (trace + C_p + H, fresh cache: a moved antenna re-traces) at
/// full and at drag quality, and the heatmap's field update at both. Run by hand (2-core VM).
#[test]
#[ignore]
fn rf_drag_update_rate() {
    use super::channel::{Band, TimeLimit};
    use super::heatmap::{compute_heat, HeatCache, HeatJob, ImgSet};
    use super::worker::{compute_once, Job};
    // (quick: the ghost and the office floor, 2 updates each; RF_BENCH: every example, 6)
    let cap = super::test_cap::Cap::new("rf_drag_update_rate", 150.0);
    let band = Band::from_start(54e6, 3.0 * 14_318_181.8);
    for (name, sc) in super::test_cap::pick(examples(), &[0, 4]) {
        let mut line = format!("{name:28}");
        for q in [1.0, 0.25] {
            let mut tp = TraceParams { rays_log2: 16, max_refl: 6, max_trans: 4, diff_order: 1, diff_rays_log2: 11, po_rays_log2: 9, f_ref: band.fc, ..TraceParams::default() };
            let (mut cr, mut cf) = (12u32, 4u32);
            let red = drag_reduce(&mut tp, &mut cr, &mut cf, q);

            let mut sc = sc.clone();
            let n = if super::test_cap::bench() { 6 } else { 2 };
            let (mut ch_ms, mut hm_ms) = (0.0, 0.0);
            for k in 0..n {
                // the first TX moved a little each update (as a drag does)
                if let Some(a) = sc.ants.iter_mut().find(|a| a.is_tx()) {
                    a.pos[0] += 0.37 * (k + 1) as f64;
                }
                let job = Job { version: k + 1, scene: Arc::new(sc.clone()), band, tp: tp.clone(), tracer: 3, cpu_rays_log2: cr, cpu_refl: cf, tl: TimeLimit::default(), cal_m: 100.0, env: 3, feed_hz: [band.fc; 8], reduced: red, sync: true, cpu_cap: 0.25 };
                let t0 = std::time::Instant::now();
                let set = compute_once(&job);
                ch_ms += t0.elapsed().as_secs_f64() * 1e3;
                if k == n - 1 {
                    line.push_str(&format!(" [trace {:.0} + C_p/H {:.0} ms, {} paths]", set.stats.ms_trace, set.stats.ms_channel, set.stats.paths));
                }
                let kq = q.sqrt();
                let hj = HeatJob { version: k + 1, job, f_hz: band.fc - 0.5 * band.fs + 1.25e6, res: (640.0 * kq) as usize, cpu_res: (256.0 * kq) as usize, img: ImgSet { q: 0, src: 0, db_lo: -90.0, db_hi: -10.0, grad: 0, wave_s: 3.0, auto: false }, rate: 30.0, cpu_s: 2.0 * q };
                let t0 = std::time::Instant::now();
                let _ = compute_heat(&hj, &mut HeatCache::default());
                hm_ms += t0.elapsed().as_secs_f64() * 1e3;
                cap.check(name);
            }
            let (c, h) = (ch_ms / n as f64, hm_ms / n as f64);
            line.push_str(&format!(" | q {q:.2}: channel {c:7.1} ms ({:5.1}/s), heatmap {h:7.1} ms ({:5.1}/s)", 1e3 / c, 1e3 / h));
            assert!(c.is_finite() && h.is_finite());
        }
        println!("{line}");
    }
}
