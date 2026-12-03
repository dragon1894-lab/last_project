// 측정 헤드 (캠식, 자기 무게로 누르는 방식)
// SG90이 캠을 돌려 슬라이더를 들어 올리고, 캠을 내리면 슬라이더가 자기 무게로
// AA − 극에 얹힙니다. 누르는 힘 = 슬라이더 무게(약 25~30g)라 항상 일정합니다.
//
// part = "assembly" : 조립 상태 보기 (출력용 아님)
// part = "frame"    : 프레임 (수직 가이드 + SG90 자리 + 고정 판)      → 1개 출력
// part = "slider"   : 슬라이더 (무게추 너트 자리 + 접촉 판 자리 + 전선 통로) → 1개 출력
// part = "cam"      : 캠 (SG90 혼에 끼움)                             → 1개 출력
// 단위 mm. 출력 전에 아래 "실측 후 확인" 값을 맞추세요.
$fn = 72;
part    = "assembly";
lifted  = true;       // assembly 보기 전용: true = 올린 상태, false = 건전지에 얹힌 상태
section = false;      // true 로 바꾸면 반으로 잘라 내부를 봄 (출력할 때는 false)

// ---------- 실측 후 확인 ----------
fit        = 0.3;     // 슬라이더와 가이드 사이 틈 (FDM 출력 기준 0.2~0.4)
disc_d     = 6.2;     // 접촉 판 자리 (니켈 판 Ø6 + 여유). − 판 지름보다 작게!
horn_hub_d = 7.4;     // SG90 혼 가운데 둥근 부분 지름 (+여유)
horn_tip_d = 4.4;     // SG90 혼 끝 폭 (+여유)
horn_len   = 15.5;    // SG90 혼 중심 ~ 끝 거리
horn_dep   = 1.9;     // 혼 두께 (+여유) = 캠 뒷면 홈 깊이
sg_screw_d = 1.8;     // SG90 고정 나사 아래 구멍 (M2 셀프태핑)

// ---------- 슬라이더 ----------
sl_w     = 16;        // 가로·세로
sl_top   = 36;        // 접촉면에서 윗면까지
boss_d   = 7;         // 아래 돌기 (접촉 판을 붙이는 곳, PLA라 절연됨)
boss_h   = 2;
disc_rec = 0.4;
tab_w    = 8;         // 캠에 얹히는 턱 (Y 폭)
tab_h    = 6;
tab_z    = 22;        // 접촉면 기준 턱 아래면 높이
tab_x2   = 27;        // 턱 끝 X 위치
nut_af   = 8.2;       // M5 너트 맞변 + 여유
nut_dep  = 12.5;      // 너트 3개 높이
wire_d   = 1.8;

// ---------- 프레임 ----------
g_in   = sl_w + 2 * fit;
g_wall = 2.5;
g_out  = g_in + 2 * g_wall;
zb     = 10;          // 프레임 기준(아래 끝)에서 건전지 − 극 윗면까지 높이 (고정 판 긴 구멍으로 ±10mm 조절)
g_z0   = zb + 3;      // 가이드 아래 끝 (건전지 위 3mm, 퍽이 밑으로 지나감)
g_h    = 40;
slot_y = tab_w / 2 + 0.6;

// ---------- 캠 / 서보 ----------
cam_x  = 20;          // 서보 축 X
cam_z  = zb + 14;     // 서보 축 높이 → 올렸을 때 건전지 위 8mm, 내렸을 때 캠과 턱 사이 2mm 틈
cam_r  = 11;          // 캠 원 반지름
cam_e  = 5;           // 편심 (들어 올리는 높이 = 2 × 5 = 10mm)
cam_t  = 4;
cam_y0 = 0;           // 캠 앞뒤 위치 (서보 혼 위)
plate_y1 = -9;        // 서보 고정 판 앞면
plate_t  = 3;
sg_cx  = cam_x + 5.5; // SG90 몸통 중심 (축이 몸통 한쪽 끝에 치우쳐 있음)

// ===== 부품 =====
module slider() {
    difference() {
        union() {
            translate([-sl_w / 2, -sl_w / 2, boss_h]) cube([sl_w, sl_w, sl_top - boss_h]);
            cylinder(d = boss_d, h = boss_h + 0.01);
            translate([sl_w / 2 - 0.01, -tab_w / 2, tab_z]) cube([tab_x2 - sl_w / 2, tab_w, tab_h]);   // 캠 턱
        }
        translate([0, 0, -0.01]) cylinder(d = disc_d, h = disc_rec);                                 // 접촉 판 자리
        translate([0, 0, sl_top - nut_dep]) cylinder(d = nut_af / cos(30), h = nut_dep + 0.1, $fn = 6);   // M5 너트 3개
        // 전선 통로: 접촉 판 뒤 → 위 → 옆으로 비켜서 → 윗면
        translate([-2, 0, -0.01]) cylinder(d = wire_d, h = 8);
        translate([-2, 0, 8]) rotate([0, -90, 0]) cylinder(d = wire_d, h = 4);
        translate([-5.8, 0, 8]) cylinder(d = wire_d, h = sl_top);
        translate([-5.8, 0, 8]) sphere(d = wire_d);
    }
}

module frame() {
    difference() {
        union() {
            // 수직 가이드
            translate([-g_out / 2, -g_out / 2, g_z0]) cube([g_out, g_out, g_h]);
            // 고정 판 (-X 쪽, 기둥에 M3 볼트 2개)
            translate([-g_out / 2 - 3, -20, g_z0]) cube([3, 40, g_h]);
            // SG90 고정 판 (-Y 쪽)
            translate([g_in / 2, plate_y1 - plate_t, cam_z - 11]) cube([sg_cx + 18 - g_in / 2, plate_t, 22]);
            translate([g_in / 2, plate_y1 - plate_t, g_z0]) cube([3, g_out / 2 + plate_y1, cam_z + 11 - g_z0]);   // 가이드와 잇는 보강
        }
        translate([-g_in / 2, -g_in / 2, g_z0 - 1]) cube([g_in, g_in, g_h + 2]);                       // 가이드 안쪽
        translate([g_in / 2 - 1, -slot_y, g_z0 - 1]) cube([g_wall + 2, 2 * slot_y, 36 + 1]);          // 턱·캠이 지나가는 홈 (+X 벽)
        for (sy = [-15, 15]) hull() for (sz = [g_z0 + 8, g_z0 + g_h - 8])                              // 높이 조절 긴 구멍
            translate([-g_out / 2 - 4, sy, sz]) rotate([0, 90, 0]) cylinder(d = 3.4, h = 5);
        translate([sg_cx - 11.6, plate_y1 - plate_t - 1, cam_z - 6.3]) cube([23.2, plate_t + 2, 12.6]);   // SG90 몸통 구멍
        for (sx = [-13.75, 13.75]) translate([sg_cx + sx, plate_y1 - plate_t - 1, cam_z]) rotate([-90, 0, 0]) cylinder(d = sg_screw_d, h = plate_t + 2);
    }
}

module cam() {
    difference() {
        translate([0, cam_e, 0]) cylinder(r = cam_r, h = cam_t);
        translate([0, 0, -0.01]) cylinder(d = 5, h = cam_t + 0.02);                                      // 혼 나사 구멍 (축 위치)
        translate([0, 0, cam_t - horn_dep]) hull() {                                                      // 서보 쪽 면의 혼 홈 (혼을 끼우고 접착, 출력할 때 위로 향함)
            cylinder(d = horn_hub_d, h = horn_dep + 0.01);
            translate([horn_len, 0, 0]) cylinder(d = horn_tip_d, h = horn_dep + 0.01);
        }
    }
}

// ===== 조립 보기용 더미 =====
module aa_dummy() {
    color([0.13, 0.25, 0.55]) translate([0, 0, zb - 50.5]) cylinder(d = 14.5, h = 50.2);
    color([0.82, 0.83, 0.85]) translate([0, 0, zb - 0.3]) cylinder(d = 7.5, h = 0.3);
}
module sg90_dummy() {
    color([0.18, 0.43, 0.82]) translate([sg_cx - 11.4, plate_y1 - 22.5 + 4, cam_z - 6.1]) cube([22.8, 22.5, 12.2]);
    color([0.18, 0.43, 0.82]) translate([sg_cx - 16.2, plate_y1, cam_z - 6.1]) cube([32.4, 2.5, 12.2]);
    color("white") translate([cam_x, plate_y1 + 2.5, cam_z]) rotate([-90, 0, 0]) cylinder(d = 5, h = 6);
}

module assembly() {
    lift = lifted ? 2 * cam_e - 2 : 0;
    color([0.75, 0.76, 0.78]) frame();
    color([0.91, 0.90, 0.87]) translate([0, 0, zb + lift]) slider();
    color([0.94, 0.62, 0.15]) translate([cam_x, cam_y0 + cam_t, cam_z]) rotate([90, 0, 0]) rotate([0, 0, lifted ? 0 : 180]) cam();
    color([0.79, 0.80, 0.82]) translate([0, 0, zb + lift]) cylinder(d = 6, h = disc_rec);
    sg90_dummy();
    aa_dummy();
}

module main() {
    if (part == "frame") frame();
    else if (part == "slider") slider();
    else if (part == "cam") cam();
    else assembly();
}

if (section) difference() { main(); translate([-60, -120, -80]) cube([200, 120, 200]); }
else main();
