// 퍽: AA 건전지를 세워 꽂아 컨베이어로 옮기는 받침
// 바닥 접점판 자리 + 퍽 안 전선 통로 + 옆면 접점판 자리 + 무게용 너트 자리
// 단위 mm. 벨트 폭과 건전지 실측값에 맞춰 아래 값을 바꾸세요.
$fn = 96;

puck_d      = 40;    // 퍽 지름 (벨트 폭 - 약 10mm 이하)
puck_h      = 25;    // 퍽 높이
hole_d      = 15.5;  // 건전지 구멍 (AA 14.5 + 여유 1)
hole_depth  = 20;    // 건전지가 꽂히는 깊이 (위로 약 30mm 노출)

plate_d     = 13;    // 바닥 접점판 자리 지름 (키트 평판을 원형으로 잘라 넣음)
plate_t     = 0.8;   // 접점판 자리 깊이

wire_d      = 2.4;   // 전선 통로 지름
pad_w       = 10;    // 옆면 접점판 폭
pad_h       = 13;    // 옆면 접점판 높이
pad_t       = 0.8;   // 옆면 접점판 자리 깊이
pad_z       = 8;     // 옆면 접점판 아래쪽 높이

nut_af      = 8;     // M5 너트 맞변 거리 (무게 추가용)
nut_t       = 4.2;   // 너트 두께
nut_r       = 13;    // 너트 자리 반지름 위치

hole_bottom = puck_h - hole_depth;   // 구멍 바닥 높이
wire_z      = hole_bottom - plate_t - wire_d / 2;
side_y      = puck_d / 2 - pad_t;    // 옆면 접점판 면 위치

section = false;   // true로 바꾸면 반으로 잘라 내부(전선 통로, 접점판 자리)를 봄. 출력할 때는 false

module puck() difference() {
    cylinder(d = puck_d, h = puck_h);

    // 건전지 구멍 + 입구 모따기
    translate([0, 0, hole_bottom]) cylinder(d = hole_d, h = hole_depth + 1);
    translate([0, 0, puck_h - 1.5]) cylinder(d1 = hole_d, d2 = hole_d + 3, h = 1.51);

    // 바닥 접점판 자리
    translate([0, 0, hole_bottom - plate_t]) cylinder(d = plate_d, h = plate_t + 0.01);

    // 전선 통로: 구멍 바닥 → 옆면(-Y 방향) → 위로 → 옆면 접점판
    translate([0, 0, wire_z]) rotate([90, 0, 0]) cylinder(d = wire_d, h = side_y - 3);
    translate([0, -(side_y - 3), wire_z]) cylinder(d = wire_d, h = pad_z + 3 - wire_z);
    translate([0, -(side_y - 3), pad_z + 3]) rotate([90, 0, 0]) cylinder(d = wire_d, h = 4);
    translate([0, 0, wire_z]) cylinder(d = wire_d, h = hole_bottom - wire_z + 0.1);

    // 옆면 접점판 자리 (평평하게 깎음)
    translate([-pad_w / 2, -puck_d / 2 - 1, pad_z]) cube([pad_w, 1 + pad_t, pad_h]);

    // 무게용 M5 너트 자리 (바닥에서 넣음, 전선 쪽 피해서 3곳)
    for (a = [90, 210, 330])
        rotate([0, 0, a]) translate([nut_r, 0, -0.01]) cylinder(d = nut_af / cos(30), h = nut_t, $fn = 6);
}

if (section) difference() { puck(); translate([0, -puck_d, -1]) cube([puck_d, 2 * puck_d, puck_h + 2]); }
else puck();
