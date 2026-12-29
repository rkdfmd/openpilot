//! lfa2: 자동 추월 상태. `carrot/auto_overtake_serv.py`가 길 이름 맨 뒤에 낱말 하나로 붙여 보낸다.
//! 뜻은 레거시 `onroad/overtake_status.py`와 같다.

use super::Frame;
use crate::service::Service as S;

/// 상태는 계속 다시 온다. 이보다 오래 끊기면 옛 문구를 남기지 않는다(초).
const MAX_AGE: f64 = 2.0;

/// 바꿔 적는 낱말
const STATES: [(&str, &str); 6] = [
    ("OT:left", "추월: 왼쪽 이동"),
    ("OT:moveright", "추월: 오른쪽 이동"),
    ("OT:pass", "추월 중"),
    ("OT:right", "추월: 복귀"),
    ("추월준비", "추월 준비"),
    ("복귀준비", "복귀 준비"),
];
/// 까닭이 뒤에 붙는 낱말
const REASONS: [(&str, &str); 9] = [
    ("자동추월:", "자동추월 "),
    ("차선모드:", ""),
    ("추월불가:", "추월 불가: "),
    ("추월종료:", "추월 종료: "),
    ("추월완료:", "추월 완료: "),
    ("추월준비:", "추월 준비: "),
    ("추월중:", "추월 중: "),
    ("추월대기:", "추월 대기: "),
    ("복귀대기:", "복귀 대기: "),
];
/// 차로 안내(`carrot/lane_guide_serv.py`): 문장 하나를 빈칸 대신 밑줄로 이어 보낸다
const LANES: &str = "차로:";
const DONE: [(&str, &str); 2] = [("오른쪽차로유지", "오른쪽 차로 유지"), ("원래차로", "원래 차로 복귀")];

/// 메시지가 끊겨도 지워야 하므로 프레임마다 부른다.
pub(super) fn update(out: &mut String, frame: &Frame) {
    out.clear();
    if frame.link.valid(S::CarrotMan) && frame.link.received_age(S::CarrotMan) <= MAX_AGE {
        let (_, word) = split(&frame.msg.man.road_name);
        write(out, word);
    }
}

/// 길 이름과 자동 추월 낱말. 낱말이 없으면 둘째는 비어 있다.
pub(super) fn split(road_name: &str) -> (&str, &str) {
    let text = road_name.trim_end();
    let start = text.rfind(' ').map_or(0, |space| space + 1);
    let (name, word) = text.split_at(start);
    let is_ours = word.starts_with("OT:")
        || word.starts_with(LANES)
        || STATES.iter().any(|(known, _)| *known == word)
        || REASONS.iter().any(|(head, _)| word.starts_with(head));
    if is_ours { (name, word) } else { (road_name, "") }
}

fn write(out: &mut String, word: &str) {
    if let Some((_, text)) = STATES.iter().find(|(known, _)| *known == word) {
        out.push_str(text);
        return;
    }
    if let Some(sentence) = word.strip_prefix(LANES) {
        out.extend(sentence.chars().map(|c| if c == '_' { ' ' } else { c }));
        return;
    }
    for (head, text) in REASONS {
        let Some(reason) = word.strip_prefix(head) else { continue };
        let is_done = head == "추월완료:";
        let known = DONE.iter().find(|(known, _)| is_done && *known == reason);
        out.push_str(text);
        out.push_str(known.map_or(reason, |(_, done)| done));
        return;
    }
}
