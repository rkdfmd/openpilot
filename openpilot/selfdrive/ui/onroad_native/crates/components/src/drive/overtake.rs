//! lfa2: 자동 추월 상태 한 줄. C3 위쪽 가운데, 신호등과 작은 알림 카드 아래에 놓는다.
//! 뜻과 색은 레거시 `onroad/overtake_status.py`와 같다.

use scene::{Painter, Rgba};

use crate::layout::Layout;
use crate::{Look, Ui};

const SIZE: f32 = 54.0;
/// 글자의 위 끝. 앞의 것이 없으면 늘 이 높이다
const TOP: f32 = 316.0;
/// 앞의 것이나 앞차 박스와 띄우는 폭
const GAP: f32 = 12.0;
/// 글자가 기준선 위와 아래로 차지하는 비율
const ASCENT: f32 = 0.86;
const DESCENT: f32 = 0.24;
/// 양옆 상태 글자와 겹치지 않는 폭
const MAX_WIDTH: f32 = 1200.0;
const MARGIN: f32 = 40.0;

/// 기다리거나 못 하는 상태
const WAITING: Rgba = Rgba::hex(0xFFC83C);
const ACTIVE: Rgba = Rgba::hex(0x42E27A);

/// 자리가 정해진 한 줄.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line<'t> {
    pub text: &'t str,
    pub color: Rgba,
    pub top: f32,
}

impl<'t> Line<'t> {
    /// 신호등이나 카드가 있으면 그 아래로 내려간다.
    pub fn new(ui: &Ui<'t>, layout: &Layout) -> Option<Self> {
        let text = ui.now.navigation.overtake.as_str();
        // 낮은 화면(웹)에는 놓을 자리가 없다.
        if text.is_empty() || !ui.is_c3() || ui.is_low() {
            return None;
        }
        Some(Self { text, color: color(text), top: TOP.max(layout.road_top + GAP) })
    }

    /// 앞차 박스는 이 아래부터 놓인다.
    pub fn end(&self) -> f32 {
        self.top + SIZE * (ASCENT + DESCENT) + GAP
    }

    pub fn draw(&self, ui: &Ui<'_>, p: &mut Painter<'_>) {
        let width = MAX_WIDTH.min(ui.width() - MARGIN * 2.0);
        let look = Look::value(SIZE, self.color).centered().within(width);
        ui.text(p, self.text, ui.width() / 2.0, self.top + SIZE * ASCENT, look);
    }
}

/// 괄호 안은 다른 쪽 차로의 까닭이라 색을 정하지 않는다.
fn color(text: &str) -> Rgba {
    let state = text.split('(').next().unwrap_or_default();
    let waits = ["대기", "종료", "꺼짐", "불가"].iter().any(|word| state.contains(word));
    if waits { WAITING } else { ACTIVE }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::Memory;
    use crate::ui::testing::{fonts, ui};
    use model::{Device, UiSnapshot};

    #[test]
    fn waiting_is_amber_and_the_other_side_does_not_matter() {
        for (text, expected) in [
            ("추월 대기: 앞차가까움", WAITING),
            ("추월 불가: 1차로", WAITING),
            ("추월 종료: 브레이크", WAITING),
            ("자동추월 꺼짐", WAITING),
            ("자동추월 켜짐", ACTIVE),
            ("추월 준비: 왼쪽(오른쪽재시도대기)", ACTIVE),
            ("추월: 왼쪽 이동", ACTIVE),
            ("현재 2/4차로, 권장 1차로 (왼쪽 1칸)", ACTIVE),
            ("차로 이동 준비: 왼쪽", ACTIVE),
            ("차로 이동 대기: 왼쪽 뒤차", WAITING),
        ] {
            assert_eq!(color(text), expected, "{text}");
        }
    }

    #[test]
    fn the_line_is_only_on_c3_and_stays_below_what_is_above() {
        let fonts = fonts();
        let mut now = UiSnapshot::default();
        now.drive.started = true;
        let place = |now: &UiSnapshot, device, road_top: f32| {
            let ui = ui(now, device, 0.0, &fonts);
            let mut layout = Layout::new(&ui, &mut Memory::default());
            layout.road_top = road_top;
            Line::new(&ui, &layout).map(|line| (line.top, line.end()))
        };
        assert_eq!(place(&now, Device::C3, 214.0), None);
        now.navigation.overtake = "추월 중".into();
        assert_eq!(place(&now, Device::C4, 214.0), None);
        assert_eq!(place(&now, Device::C3, 214.0).unwrap().0, TOP);
        let (top, end) = place(&now, Device::C3, 336.0).unwrap();
        assert!(top > 336.0 && end > top + SIZE);
    }
}
