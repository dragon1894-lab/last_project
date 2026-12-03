// 받침대: 팔레트 트레이와 분류함을 퍽 높이에 맞춰 올리는 속 빈 상자
// 벨트 높이를 잰 뒤 height 를 정하세요 (목표: 집는 높이를 퍽 위 건전지 높이와 비슷하게).
// 단위 mm
width  = 130;   // 올릴 물건 가로 + 여유
depth  = 60;    // 올릴 물건 세로 + 여유
height = 80;    // 받침대 높이 (실측 후 변경)
wall   = 3;
lip    = 4;     // 물건이 미끄러지지 않게 위쪽 테두리 높이

difference() {
    cube([width + 2 * wall, depth + 2 * wall, height + lip]);
    translate([wall, wall, height]) cube([width, depth, lip + 1]);          // 위쪽 자리
    translate([wall, wall, -1]) cube([width, depth, height - wall + 1]);    // 속 비우기
    // 옆면 손잡이 겸 무게 줄이기 창
    for (x = [width * 0.25, width * 0.75])
        translate([x - 15 + wall, -1, height * 0.3]) cube([30, depth + 2 * wall + 2, height * 0.35]);
}
