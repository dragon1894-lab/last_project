// 측정 헤드 (세 부품): 수직 가이드 + 홀더 + 피스톤
//  part = "guide"  : 컨베이어 옆 기둥에 고정. 홀더가 위아래로만 움직이게 잡아 줌
//  part = "holder" : 포고핀을 꽂고, 옆 홈에 SG90 혼 끝 핀이 들어감
//  part = "piston" : 홀더 아래 구멍 안에서 미끄러지며, 밑면에 볼록 니켈 판(Ø6 이하)을 붙임
// 포고핀 몸통 굵기와 건전지 − 판 지름을 실측하고 값을 바꾸세요.
// 단위 mm
$fn = 72;
part = "holder";          // "guide", "holder", "piston"

hold_w      = 16;         // 홀더 가로·세로
hold_h      = 22;         // 홀더 높이
fit_clear   = 0.2;        // 가이드와 홀더 사이 틈 (0.1~0.2)
bore_d      = 6.6;        // 피스톤이 들어가는 구멍
bore_h      = 9;          // 구멍 깊이
pogo_d      = 1.9;        // 포고핀 몸통 지름 (실측 후 -0.1 정도로 꽉 끼게)
slot_len    = 16;         // 서보 혼 핀이 가로로 움직이는 홈 길이
slot_w      = 2.4;        // 홈 폭 (혼 핀 Ø2 + 여유)
slot_z      = 18;         // 홈 높이 위치

guide_wall  = 2.5;
guide_h     = 32;
window_w    = 6;          // 가이드 옆 창 폭 (혼 핀이 오르내리는 길)
window_h    = 16;
flange_t    = 3;
flange_w    = 40;
mount_d     = 3.4;        // M3

piston_d    = 6.4;
piston_h    = 4;
disc_d      = 6.2;        // 볼록 니켈 판 자리 (판 Ø6 이하)
disc_rec    = 0.4;
groove_w    = 1.2;        // GND 전선이 지나는 피스톤 옆 홈

module holder() {
    difference() {
        translate([-hold_w / 2, -hold_w / 2, 0]) cube([hold_w, hold_w, hold_h]);
        translate([0, 0, -0.01]) cylinder(d = bore_d, h = bore_h);                   // 피스톤 구멍
        translate([0, 0, bore_h - 0.02]) cylinder(d = pogo_d, h = 7);                // 포고핀 자리
        translate([0, 0, bore_h - 0.02]) cylinder(d = 1.2, h = hold_h);              // 포고핀 뒤쪽 숨구멍
        translate([-slot_len / 2, hold_w / 2 - 4, slot_z - slot_w / 2]) cube([slot_len, 4.1, slot_w]);   // 혼 핀 홈
        translate([bore_d / 2 - 0.6, -0.8, -0.01]) cube([2.4, 1.6, hold_h + 0.02]);  // GND 전선 통로
    }
}

module guide() {
    in_w = hold_w + 2 * fit_clear;
    out_w = in_w + 2 * guide_wall;
    difference() {
        union() {
            translate([-out_w / 2, -out_w / 2, 0]) cube([out_w, out_w, guide_h]);
            translate([-flange_w / 2, -out_w / 2 - flange_t, guide_h - 12]) cube([flange_w, flange_t, 12]);   // 기둥에 다는 판
        }
        translate([-in_w / 2, -in_w / 2, -0.01]) cube([in_w, in_w, guide_h + 0.02]);
        translate([-window_w / 2, out_w / 2 - guide_wall - 0.5, guide_h - window_h - 4]) cube([window_w, guide_wall + 1, window_h]);   // 혼 핀 창
        for (s = [-1, 1]) translate([s * (flange_w / 2 - 5), -out_w / 2 + 0.5, guide_h - 6]) rotate([90, 0, 0]) cylinder(d = mount_d, h = flange_t + 1);
    }
}

module piston() {
    difference() {
        cylinder(d = piston_d, h = piston_h);
        translate([0, 0, -0.01]) cylinder(d = disc_d, h = disc_rec);                 // 판 붙이는 자리
        translate([0, 0, piston_h - 0.6]) cylinder(d1 = 0.6, d2 = 1.4, h = 0.61);   // 포고핀 끝이 누르는 오목 자리
        translate([piston_d / 2 - groove_w, -groove_w / 2, -0.01]) cube([groove_w + 0.01, groove_w, piston_h + 0.02]);   // 전선 홈
    }
}

section = false;   // true로 바꾸면 반으로 잘라 내부(피스톤 구멍, 포고핀 자리)를 봄. 출력할 때는 false

module main() { if (part == "guide") guide(); else if (part == "piston") piston(); else holder(); }
if (section) difference() { main(); translate([0, -50, -50]) cube([50, 100, 100]); }
else main();
