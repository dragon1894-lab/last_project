// 계단 퍽: 아래 68x68 (가이드 레일 사이, 측정 자리 판스프링이 띠에 닿음) + 위 35x35 (로봇팔 1 집게가 잡음)
// AA 건전지를 + 극이 아래로 가게 세워 꽂음. 단위 mm
// 아래 단 옆면에 금속 띠를 한 바퀴 둘러서 어느 면이 레일 판스프링에 닿아도 + 극 연결
$fn = 96;

base_w   = 68;    // 아래 단 가로 = 세로 (레일 간격 약 70, 판스프링은 안쪽으로 튀어나와 눌러 닿음)
base_h   = 12;    // 아래 단 높이
base_ch  = 3;     // 아래 단 모서리 깎음
top_w    = 35;    // 위 단 가로 = 세로 (집게 최대 40 → 양쪽 2.5 여유)
top_h    = 18;    // 위 단 높이 (전체 30)
top_ch   = 2;     // 위 단 모서리 깎음

hole_d      = 15.5;  // 건전지 구멍 (AA 14.5 + 여유 1)
hole_bottom = 5;     // 구멍 바닥 높이 → 깊이 25, 건전지 약 25.5 위로 나옴

plate_d  = 13;    // 바닥 접점판 자리 (스프링 키트 평판을 원형으로 잘라 넣음)
plate_t  = 0.8;

band_z0  = 3;     // 금속 띠 아래 높이
band_z1  = 10;    // 금속 띠 위 높이 (폭 7)
band_t   = 0.3;   // 띠 홈 깊이 (띠가 표면과 평평)

wire_d   = 2.4;   // 전선 통로
nut_af   = 8.2;   // M5 너트 맞변 8 + 여유 0.2
nut_t    = 4.2;   // 너트 두께 4 + 여유
nut_p    = 26;    // 너트 중심 위치 (모서리 4곳, 위 단 바깥 = 사이사이 턱 부분)

part    = "puck"; // "puck": 퍽 / "test": 구멍 맞춤 시험편 (15.3, 15.5, 15.7)
section = false;  // true: 반으로 잘라 속(전선 통로, 너트 자리) 보기. 출력할 때는 false

total_h = base_h + top_h;
wire_z  = hole_bottom - plate_t - wire_d / 2;   // 3.0
side    = base_w / 2 - 3;                       // 통로가 꺾이는 곳 (바깥에서 3 안쪽)
band_m  = (band_z0 + band_z1) / 2;              // 6.5

module rbox(w, h, c) linear_extrude(h)
    offset(delta = c, chamfer = true) square(w - 2 * c, center = true);

module puck() difference() {
    union() {
        // 아래 단: 띠 높이만 0.3 안쪽으로
        rbox(base_w, band_z0, base_ch);
        translate([0, 0, band_z0 - 0.01]) rbox(base_w - 2 * band_t, band_z1 - band_z0 + 0.02, base_ch - band_t * 0.6);
        translate([0, 0, band_z1]) rbox(base_w, base_h - band_z1, base_ch);
        // 위 단
        translate([0, 0, base_h - 0.01]) rbox(top_w, top_h + 0.01, top_ch);
    }

    // 건전지 구멍 + 입구 모따기
    translate([0, 0, hole_bottom]) cylinder(d = hole_d, h = total_h);
    translate([0, 0, total_h - 1.5]) cylinder(d1 = hole_d, d2 = hole_d + 3, h = 1.51);

    // 바닥 접점판 자리
    translate([0, 0, hole_bottom - plate_t]) cylinder(d = plate_d, h = plate_t + 0.01);

    // 전선 통로: 구멍 바닥 → -Y 쪽으로 → 위로 → 띠 안쪽 창
    // 꺾이는 곳마다 구를 넣고 구 사이를 hull로 이어서 매끈한 관으로 만듦
    wire_path = [[0, 0, hole_bottom + 0.1], [0, 0, wire_z], [0, -side, wire_z], [0, -side, band_m], [0, -base_w / 2 - 1, band_m]];
    for (i = [0 : len(wire_path) - 2])
        hull() { translate(wire_path[i]) sphere(d = wire_d, $fn = 24); translate(wire_path[i + 1]) sphere(d = wire_d, $fn = 24); }
    // 납땜 자리 창 (띠 안쪽)
    translate([-2.5, -base_w / 2 - 1, band_m - 2.5]) cube([5, 1 + band_t + 0.8, 5]);

    // M5 너트 자리 4곳 (바닥에서 넣음)
    for (x = [-nut_p, nut_p], y = [-nut_p, nut_p])
        translate([x, y, -0.01]) rotate([0, 0, 45]) cylinder(d = nut_af / cos(30), h = nut_t, $fn = 6);
}

// 구멍 맞춤 시험편: 66 x 22 x 10, 구멍 깊이 8 (바닥 2 막힘)
module test_piece() difference() {
    translate([0, 0, 0]) cube([66, 22, 10]);
    for (i = [0 : 2]) translate([11 + i * 22, 11, 2]) cylinder(d = [15.3, 15.5, 15.7][i], h = 9);
    // 칸 구별: 왼쪽부터 홈 1, 2, 3개
    for (i = [0 : 2], j = [0 : i]) translate([11 + i * 22 - 3 + j * 3, -0.01, 7]) cube([1.2, 0.8, 3.1]);
}

if (part == "test") test_piece();
else if (section) difference() { puck(); translate([0, -base_w, -1]) cube([base_w, 2 * base_w, total_h + 2]); }
else puck();
