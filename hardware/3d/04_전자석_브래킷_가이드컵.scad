// 전자석 브래킷 + 가이드 컵 (두 부품)
//  part = "bracket" : 집게 손목판 아래에 볼트로 달고, 가운데에 전자석을 고정
//  part = "cup"     : 전자석 몸통 아래쪽에 끼워, 건전지 윗부분을 감싸 흔들림을 막음
// 집게 손목판의 실제 볼트 구멍 간격과 전자석 나사(M3/M4)를 확인하고 값을 바꾸세요.
// 단위 mm
$fn = 96;
part = "bracket";        // "bracket" 또는 "cup"

mag_d        = 20;       // 전자석 지름 (20/15)
mag_h        = 15;       // 전자석 높이
mag_screw_d  = 4.4;      // 전자석 뒷면 볼트 구멍 (M4=4.4, M3=3.4)

mount_pitch  = 20;       // 손목판 볼트 간격 (실측)
mount_hole_d = 3.4;      // 손목판 볼트 (M3)
plate_t      = 4;
plate_w      = 34;
plate_d      = 26;
seat_h       = 5;        // 전자석 윗부분을 잡아 주는 링 높이

aa_d         = 14.5;
cup_clear    = 0.5;      // 건전지와 컵 사이 여유
cup_depth    = 6;        // 전자석 면 아래로 내려오는 길이 (건전지 윗부분을 감싸는 깊이)
cup_wall     = 1.6;
cup_grip_h   = 7;        // 전자석 몸통에 끼워지는 길이

module bracket() {
    difference() {
        union() {
            translate([-plate_w / 2, -plate_d / 2, 0]) cube([plate_w, plate_d, plate_t]);
            translate([0, 0, -seat_h]) cylinder(d = mag_d + 4, h = seat_h);
        }
        translate([0, 0, -seat_h - 0.1]) cylinder(d = mag_d + 0.3, h = seat_h + 0.1);   // 전자석 윗부분이 들어가는 자리
        translate([0, 0, -1]) cylinder(d = mag_screw_d, h = plate_t + 2);               // 전자석 볼트
        translate([0, 0, plate_t - 2]) cylinder(d = mag_screw_d * 1.9, h = 2.1);        // 볼트 머리 자리
        for (s = [-1, 1]) translate([s * mount_pitch / 2, 0, -1]) cylinder(d = mount_hole_d, h = plate_t + 2);
        translate([mag_d / 2 - 1, -1.5, -seat_h - 0.1]) cube([4, 3, seat_h + 0.2]);    // 전자석 전선 통로
    }
}

module cup() {
    in_low = aa_d + 2 * cup_clear;
    difference() {
        union() {
            cylinder(d = mag_d + 2 * cup_wall + 0.3, h = cup_grip_h);                    // 전자석 몸통을 감싸는 부분
            translate([0, 0, -cup_depth]) cylinder(d = mag_d + 2 * cup_wall + 0.3, h = cup_depth);
        }
        translate([0, 0, -0.01]) cylinder(d = mag_d + 0.3, h = cup_grip_h + 0.02);      // 전자석이 들어가는 자리
        translate([0, 0, -cup_depth - 0.01]) cylinder(d1 = in_low + 5, d2 = in_low, h = cup_depth * 0.6);   // 깔때기 입구
        translate([0, 0, -cup_depth * 0.4 - 0.02]) cylinder(d = in_low, h = cup_depth * 0.4 + 0.04);
        translate([mag_d / 2 - 1, -1.5, cup_grip_h - 4]) cube([4, 3, 4.1]);              // 전선 통로
    }
}

section = false;   // true로 바꾸면 반으로 잘라 내부를 봄. 출력할 때는 false

module main() { if (part == "bracket") bracket(); else cup(); }
if (section) difference() { main(); translate([0, -50, -50]) cube([50, 100, 100]); }
else main();
