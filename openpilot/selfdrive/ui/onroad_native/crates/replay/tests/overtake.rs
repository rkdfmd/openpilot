//! lfa2: 자동 추월 문구와 차 사진을 끝까지 그린다. `CARROT_TEST_IMAGES`가 있으면 눈으로 볼 그림을 남긴다.

mod driving;

use std::path::Path;

use components::{Eye, Layer, Layers};
use driving::{camera, drive};
use model::{Alert, AlertSize, Device, Indicator, Sides, Signal, TirePressure, UiSnapshot};
use raster::cpu::Canvas;
use replay::studio::{Library, Studio, save_png};

struct Case {
    name: &'static str,
    bright: bool,
    text: &'static str,
    change: fn(&mut UiSnapshot),
}

const CASES: [Case; 5] = [
    Case { name: "lanes", bright: true, text: "현재 2~3/4차로, 권장 1·2차로 (왼쪽 1칸)", change: |_| {} },
    Case { name: "waiting", bright: false, text: "추월 대기: 앞차가까움", change: |_| {} },
    Case {
        name: "moving",
        bright: true,
        text: "추월: 왼쪽 이동",
        change: |now| {
            let text = ("좌 · 차선변경".into(), "점등 확인".into());
            now.navigation.indicator =
                Some(Indicator { text1: text.0, text2: text.1, ..Indicator::default() });
        },
    },
    Case {
        name: "signal",
        bright: false,
        text: "추월 준비: 왼쪽(오른쪽재시도대기)",
        change: |now| now.navigation.signal = Signal::Green,
    },
    Case {
        name: "alert",
        bright: true,
        text: "추월 중",
        change: |now| {
            now.drive.alert =
                Some(Alert {
                    text1: "핸들을 잡으세요".into(), size: AlertSize::Mid, ..Alert::default()
                });
        },
    },
];

#[test]
fn the_overtake_line_is_drawn_on_c3_only() {
    let library = Library::open(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets"))).unwrap();
    for device in [Device::C3, Device::C4] {
        for case in &CASES {
            let glyphs = [Layers::default(), Layers::default().without([Layer::Overtake])].map(|layers| {
                let mut studio = Studio::new(&library, None, device, "ko").unwrap();
                for frame in 0..=30 {
                    let mut now = drive(case.bright, false);
                    now.settings.show_tpms = 1;
                    let side = |left, right| Sides { left, right };
                    now.car.tires = Some(TirePressure { front: side(36.0, 37.0), rear: side(35.0, 29.0) });
                    now.navigation.overtake = case.text.into();
                    (case.change)(&mut now);
                    studio.compose(&now, f64::from(frame) * 0.05, Some(Eye::Road), layers);
                }
                let count = studio.scene().glyphs.len();
                if layers == Layers::default() {
                    let mut canvas = Canvas::default();
                    let camera = if case.bright { camera(238, 150) } else { camera(22, 34) };
                    studio.paint_cpu(Some(&camera), &mut canvas);
                    assert_eq!(studio.missing(), 0, "{device:?} {}", case.name);
                    if let Ok(folder) = std::env::var("CARROT_TEST_IMAGES") {
                        let name = format!("overtake-{device:?}-{}.png", case.name).to_lowercase();
                        save_png(&Path::new(&folder).join(name), &canvas).unwrap();
                    }
                }
                count
            });
            // 큰 경고가 뜨면 비킨다.
            let shown = device == Device::C3 && case.name != "alert";
            assert_eq!(glyphs[0] > glyphs[1], shown, "{device:?} {}", case.name);
        }
    }
}
