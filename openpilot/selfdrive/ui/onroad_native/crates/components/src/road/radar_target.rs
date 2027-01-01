//! 레이더 표시. 레이더가 잡은 주변 차의 속도를 차 지붕 위에 작게, 거리를 그 아래 더 작게 적는다.
//! 서로 겹쳐도 옮기지 않는다. 옮기면 어느 차의 숫자인지 알 수 없다.

use core::fmt::Write;

use arrayvec::{ArrayString, ArrayVec};
use model::{Car, Lead, LeadSource, RadarTarget};
use scene::{Painter, Point, Rgba};

use super::RoadScene;
use super::lead_box::meters_text;
use crate::tokens::radar_target::{self, Tokens, c3};
use crate::{Look, Ui, point_at, round, state};

/// 설정 `ShowRadarInfo`의 단계.
const WITH_DISTANCE: i32 = 2;
const WITH_STILL: i32 = 3;

/// lfa2: 같은 방향으로 가는 차는 순정 레이더가 닿는 데까지 적는다. 멈춘 것과 마주 오는 차는 지평선에 몰려 그대로 둔다.
const FAR: f32 = 200.0;
const FAR_OTHER: f32 = 110.0;

/// 적을 문구와 색.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mark {
    pub speed: ArrayString<12>,
    /// 비어 있으면 적지 않는다
    pub distance: ArrayString<8>,
    pub color: Rgba,
}

fn is_still(target: &RadarTarget, t: &Tokens) -> bool {
    target.speed.hypot(target.lateral_speed) <= t.still_speed
}

/// lfa2: 화면의 내 속도는 계기판 속도라 실제보다 조금 높다. 주변 차도 같은 기준으로 적는다. `ui/cluster_speed.py`
fn cluster_ratio(car: &Car) -> f32 {
    let ratio = car.speed_kph / (car.v_ego_mps * 3.6);
    let known = car.v_ego_mps >= 5.0 && car.speed_kph > 0.0 && ratio.is_finite();
    if known { ratio.clamp(0.9, 1.1) } else { 1.0 }
}

/// 앞차 박스가 이미 감싼 차.
fn is_lead(target: &RadarTarget, lead: Option<&Lead>) -> bool {
    lead.is_some_and(|lead| {
        (lead.distance - target.distance).abs() < 4.5 && (lead.lateral - target.lateral).abs() < 1.5
    })
}

/// 이 대상을 보여줄지, 보여주면 무엇을 적을지. 마주 오는 차는 기존 UI 처럼 빼기 부호와 빨강이다.
pub fn resolve(ui: &Ui<'_>, target: &RadarTarget) -> Option<Mark> {
    let t = radar_target::get(ui.device);
    let mode = ui.now.settings.show_radar_info;
    let still = is_still(target, t);
    let far = if still || target.speed < 0.0 { FAR_OTHER } else { FAR };
    let in_range = target.distance > 2.5 && target.distance <= far;
    if mode <= 0 || !in_range || is_lead(target, state::lead(ui.now)) {
        return None;
    }
    if still && ui.is_c3() && mode < WITH_STILL {
        return None;
    }
    let oncoming = target.speed < 0.0;
    let speed = round(ui.speed(target.speed * 3.6 * cluster_ratio(&ui.now.car)).abs());
    let sign = if oncoming && speed > 0 { "-" } else { "" };
    let (mut text, mut distance) = (ArrayString::new(), ArrayString::new());
    let _ = if still { write!(text, "*") } else { write!(text, "{sign}{speed}") };
    if ui.is_c3() && !still && mode >= WITH_DISTANCE {
        distance = meters_text(target.distance);
    }
    let color = if still {
        t.color
    } else if oncoming {
        t.oncoming
    } else if target.speed < ui.now.car.v_ego_mps - t.closing {
        t.caution
    } else {
        t.color
    };
    Some(Mark { speed: text, distance, color })
}

/// lfa2: 레이더로 잰 앞차의 속도. 박스 윗변 위에 적는다. 카메라로만 본 앞차의 속도는 부정확해서 적지 않는다.
pub fn lead_mark(ui: &Ui<'_>) -> Option<Mark> {
    let lead = state::lead(ui.now).filter(|lead| lead.source != LeadSource::Vision)?;
    let target = RadarTarget {
        distance: lead.distance,
        speed: lead.speed.filter(|speed| speed.is_finite())?.max(0.0),
        ..RadarTarget::default()
    };
    if ui.now.settings.show_radar_info <= 0 {
        return None;
    }
    let t = radar_target::get(ui.device);
    let car = &ui.now.car;
    let mut speed = ArrayString::new();
    let _ = write!(speed, "{}", round(ui.speed(target.speed * 3.6 * cluster_ratio(car))));
    let color = if target.speed < car.v_ego_mps - t.closing { t.caution } else { t.color };
    Some(Mark { speed, distance: ArrayString::new(), color })
}

struct Seen {
    distance: f32,
    at: Point,
    mark: Mark,
}

/// 화면 안에 있는 대상들. 먼 차부터 그려서 겹치면 가까운 차가 위에 온다.
fn visible(ui: &Ui<'_>, scene: &RoadScene<'_>, t: &Tokens) -> ArrayVec<Seen, 48> {
    let lane = &scene.road.lanes[2];
    // 차선 점은 이미 도로 바닥 높이다.
    let (ground, lift) = if lane.len() > 1 { (lane, 0.0) } else { (&scene.road.path, 1.22) };
    let view = scene.view;
    let see = |target: &RadarTarget| {
        let mark = resolve(ui, target)?;
        let height = if is_still(target, t) { t.still_height } else { t.car_height };
        let z = point_at(ground, target.distance).z + lift - height;
        let (x, y) = (target.distance, -target.lateral);
        let at = scene.projection.visible(x, y, z)?;
        let inside = at.x >= view.x && at.x <= view.right() && at.y >= view.y && at.y <= view.bottom();
        inside.then_some(Seen { distance: target.distance, at, mark })
    };
    let mut out: ArrayVec<Seen, 48> = scene.road.radar.iter().filter_map(see).collect();
    out.sort_unstable_by(|a, b| b.distance.total_cmp(&a.distance));
    out
}

pub fn draw(ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
    let t = radar_target::get(ui.device);
    for Seen { at, mark, .. } in visible(ui, scene, t) {
        let mut bottom = at.y - t.above;
        if !mark.distance.is_empty() {
            let look = Look::value(c3::DISTANCE_SIZE, c3::DISTANCE).centered();
            ui.text(p, &mark.distance, at.x, bottom, look);
            bottom -= c3::LINE;
        }
        ui.text(p, &mark.speed, at.x, bottom, Look::value(t.size, mark.color).centered());
    }
    if let (Some(place), Some(mark)) = (scene.lead, lead_mark(ui)) {
        ui.text(p, &mark.speed, place.x, place.top - t.above, Look::value(t.size, mark.color).centered());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};

    const CAR: RadarTarget = RadarTarget { distance: 42.4, lateral: 3.0, speed: 20.0, lateral_speed: 0.0 };

    fn text(device: Device, mode: i32, target: RadarTarget) -> Option<(String, String)> {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.settings.show_radar_info = mode;
        now.car.v_ego_mps = 20.0;
        now.road.lead = Some(Lead { distance: 60.0, ..Lead::default() });
        resolve(&ui(&now, device, 0.0, &fonts), &target)
            .map(|mark| (mark.speed.to_string(), mark.distance.to_string()))
    }

    fn shown(speed: &str, distance: &str) -> Option<(String, String)> {
        Some((speed.to_owned(), distance.to_owned()))
    }

    #[test]
    fn each_level_shows_more() {
        let still = RadarTarget { speed: 0.5, ..CAR };
        assert_eq!(text(Device::C3, 0, CAR), None);
        assert_eq!(text(Device::C3, 1, CAR), shown("72", ""));
        assert_eq!(text(Device::C3, 2, CAR), shown("72", "42m"));
        let near = RadarTarget { distance: 7.25, ..CAR };
        assert_eq!(text(Device::C3, 2, near), shown("72", "7.3m"));
        assert_eq!(text(Device::C4, 2, near), shown("72", ""));
        assert_eq!(text(Device::C3, 3, CAR), shown("72", "42m"));
        assert_eq!(text(Device::C4, 2, CAR), shown("72", ""));
        assert_eq!(text(Device::C3, 2, still), None);
        assert_eq!(text(Device::C3, 3, still), shown("*", ""));
        assert_eq!(text(Device::C4, 1, still), shown("*", ""));
    }

    #[test]
    fn the_lead_car_and_far_cars_are_left_out() {
        assert_eq!(text(Device::C3, 3, RadarTarget { distance: 58.0, lateral: 0.5, ..CAR }), None);
        assert_eq!(text(Device::C3, 1, RadarTarget { distance: 199.0, ..CAR }), shown("72", ""));
        assert_eq!(text(Device::C3, 3, RadarTarget { distance: 201.0, ..CAR }), None);
        assert_eq!(text(Device::C3, 3, RadarTarget { distance: 111.0, speed: 0.5, ..CAR }), None);
        assert_eq!(text(Device::C3, 3, RadarTarget { distance: 111.0, speed: -20.0, ..CAR }), None);
        assert_eq!(text(Device::C3, 3, RadarTarget { distance: 2.0, ..CAR }), None);
    }

    #[test]
    fn speeds_are_shown_like_our_own_on_the_cluster() {
        let fonts = fonts();
        let shown = |v_ego_mps: f32, speed_kph: f32, speed: f32| {
            let mut now = UiSnapshot::default();
            now.settings.show_radar_info = 1;
            (now.car.v_ego_mps, now.car.speed_kph) = (v_ego_mps, speed_kph);
            resolve(&ui(&now, Device::C3, 0.0, &fonts), &RadarTarget { speed, ..CAR })
                .unwrap()
                .speed
                .to_string()
        };
        assert_eq!(shown(97.0 / 3.6, 100.0, 97.0 / 3.6), "100");
        assert_eq!(shown(97.0 / 3.6, 100.0, 78.0 / 3.6), "80");
        assert_eq!(shown(97.0 / 3.6, 0.0, 78.0 / 3.6), "78");
        assert_eq!(shown(3.0, 13.0, 36.0 / 3.6), "36");
    }

    #[test]
    fn the_radar_speed_of_the_lead_is_shown() {
        let fonts = fonts();
        let shown = |mode: i32, source: LeadSource, speed: Option<f32>| {
            let mut now = UiSnapshot::default();
            now.settings.show_radar_info = mode;
            (now.car.v_ego_mps, now.car.speed_kph) = (97.0 / 3.6, 100.0);
            now.road.lead = Some(Lead { distance: 180.0, source, speed, ..Lead::default() });
            lead_mark(&ui(&now, Device::C3, 0.0, &fonts)).map(|mark| (mark.speed.to_string(), mark.color))
        };
        let slow = Some(78.0 / 3.6);
        assert_eq!(shown(1, LeadSource::Scc, slow), Some(("80".to_owned(), radar_target::C3.caution)));
        assert_eq!(shown(1, LeadSource::Track, Some(97.0 / 3.6)).unwrap().1, radar_target::C3.color);
        assert_eq!(shown(1, LeadSource::Vision, slow), None);
        assert_eq!(shown(1, LeadSource::Scc, None), None);
        assert_eq!(shown(0, LeadSource::Scc, slow), None);
    }

    #[test]
    fn slower_cars_are_marked_with_caution() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.settings.show_radar_info = 1;
        now.car.v_ego_mps = 20.0;
        let ui = ui(&now, Device::C3, 0.0, &fonts);
        let color = |speed| resolve(&ui, &RadarTarget { speed, ..CAR }).unwrap().color;
        assert_eq!(color(17.6), radar_target::C3.color);
        assert_eq!(color(17.4), radar_target::C3.caution);
    }

    #[test]
    fn oncoming_cars_have_a_minus_and_are_red() {
        let oncoming = RadarTarget { speed: -20.0, ..CAR };
        assert_eq!(text(Device::C3, 1, oncoming), shown("-72", ""));
        assert_eq!(text(Device::C3, 2, oncoming), shown("-72", "42m"));
        assert_eq!(text(Device::C4, 1, oncoming), shown("-72", ""));
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.settings.show_radar_info = 3;
        now.car.v_ego_mps = 20.0;
        for device in [Device::C3, Device::C4] {
            let ui = ui(&now, device, 0.0, &fonts);
            let color = |speed| resolve(&ui, &RadarTarget { speed, ..CAR }).unwrap().color;
            assert_eq!(color(-20.0), radar_target::get(device).oncoming);
            // 거의 멈춘 것은 방향을 믿지 않는다.
            assert_eq!(color(-1.0), radar_target::get(device).color);
        }
    }
}
