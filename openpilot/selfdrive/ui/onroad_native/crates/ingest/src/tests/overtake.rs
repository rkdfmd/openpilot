//! lfa2: 길 이름 뒤에 붙어 오는 자동 추월 상태.

use super::Bench;
use crate::Service;

#[test]
fn the_status_is_read_from_the_last_word_and_kept_out_of_the_road_name() {
    let mut bench = Bench::driving();
    for (sent, name, status) in [
        ("경부고속도로 추월대기:앞차가까움", "경부고속도로", "추월 대기: 앞차가까움"),
        ("경부고속도로 60,turn,left route=54.3 OT:left", "경부고속도로", "추월: 왼쪽 이동"),
        ("OT:moveright", "", "추월: 오른쪽 이동"),
        ("OT:pass", "", "추월 중"),
        ("OT:right", "", "추월: 복귀"),
        ("OT:unknown", "", ""),
        ("추월준비:왼쪽(오른쪽재시도대기)", "", "추월 준비: 왼쪽(오른쪽재시도대기)"),
        ("추월중:느린차3대", "", "추월 중: 느린차3대"),
        ("추월불가:1차로", "", "추월 불가: 1차로"),
        ("추월종료:브레이크", "", "추월 종료: 브레이크"),
        ("추월완료:오른쪽차로유지", "", "추월 완료: 오른쪽 차로 유지"),
        ("추월완료:원래차로", "", "추월 완료: 원래 차로 복귀"),
        ("복귀대기:뒤차", "", "복귀 대기: 뒤차"),
        ("복귀준비", "", "복귀 준비"),
        ("자동추월:꺼짐", "", "자동추월 꺼짐"),
        ("차선모드:레인리스", "", "레인리스"),
        (
            "강남대로 차로:현재_2/4차로,_권장_1차로_(왼쪽_1칸)",
            "강남대로",
            "현재 2/4차로, 권장 1차로 (왼쪽 1칸)",
        ),
        ("차로:차로_이동_대기:_왼쪽_뒤차", "", "차로 이동 대기: 왼쪽 뒤차"),
        ("강남대로", "강남대로", ""),
        ("", "", ""),
    ] {
        bench.send(Service::CarrotMan, |e| e.init_carrot_man().set_sz_pos_road_name(sent));
        let guide = &bench.next().navigation;
        assert_eq!((guide.road_name.as_str(), guide.overtake.as_str()), (name, status), "{sent}");
    }
}

#[test]
fn an_old_or_invalid_status_is_not_shown() {
    let mut bench = Bench::driving();
    let send = |bench: &mut Bench, valid| {
        bench.send_marked(Service::CarrotMan, valid, |e| {
            e.init_carrot_man().set_sz_pos_road_name("OT:pass");
        });
    };
    send(&mut bench, true);
    assert_eq!(bench.next().navigation.overtake, "추월 중");
    assert_eq!(bench.after(3_000_000_000).navigation.overtake, "");
    send(&mut bench, false);
    assert_eq!(bench.next().navigation.overtake, "");
}
