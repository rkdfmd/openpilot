//! lfa2: 레이더로 잰 앞차의 속도를 박스 위에 적는다. `CARROT_TEST_IMAGES`가 있으면 눈으로 볼 그림을 남긴다.

mod driving;

use std::path::Path;

use components::{Eye, Layers};
use driving::{camera, drive};
use model::{Device, Lead, LeadSource};
use raster::cpu::Canvas;
use replay::studio::{Library, Studio, save_png};

#[test]
fn the_speed_is_drawn_above_the_box_near_and_far() {
    let library = Library::open(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets"))).unwrap();
    for device in [Device::C3, Device::C4] {
        for distance in [12.0, 40.0, 110.0, 190.0] {
            let glyphs = [0, 1].map(|mode| {
                let mut studio = Studio::new(&library, None, device, "ko").unwrap();
                for frame in 0..=30 {
                    let mut now = drive(true, false);
                    now.settings.show_radar_info = mode;
                    now.road.radar.clear();
                    now.road.lead = Some(Lead {
                        distance,
                        lateral: 0.0,
                        relative_speed: Some(-5.0),
                        speed: Some(now.car.v_ego_mps - 5.0),
                        source: LeadSource::Scc,
                    });
                    studio.compose(&now, f64::from(frame) * 0.05, Some(Eye::Road), Layers::default());
                }
                if let (1, Ok(folder)) = (mode, std::env::var("CARROT_TEST_IMAGES")) {
                    let mut canvas = Canvas::default();
                    studio.paint_cpu(Some(&camera(238, 150)), &mut canvas);
                    let name = format!("lead-{device:?}-{distance}.png").to_lowercase();
                    save_png(&Path::new(&folder).join(name), &canvas).unwrap();
                }
                studio.scene().glyphs.len()
            });
            assert!(glyphs[1] > glyphs[0], "{device:?} {distance} {glyphs:?}");
        }
    }
}
