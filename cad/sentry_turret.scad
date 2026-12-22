// =====================================================================
// Sealed sentry-style turret for the animal deterrent system
// Szatmari Zalan (AOLGK8), SZTE 2025
//
// Concept: every servo lives inside a gasketed shell.
//   pedestal  : holds the PAN servo (shaft up), gasketed cap, cable gland
//   yoke base : rotating cap with drip skirt + labyrinth ring, drives the pan horn
//   yoke arms : two arms bolted on the yoke base, left arm = tilt servo seat
//   yoke cover: gasketed box over the TILT servo
//   capsule   : sealed head with camera window, nozzle + laser bosses, rain hood
//   capsule lid: gasketed rear lid with PG7 gland and nozzle-tube hole
// Forward direction is +X. Tilt axis is Y. Pan axis is Z.
// Print: PETG or ASA, 0.2 mm layer, 5 perimeters, 50% infill.
// =====================================================================

$fn = 64;

PART = "assembly";   // pedestal | cap | yoke_base | yoke_arms | yoke_cover | capsule | lid | assembly
ASM  = "all";        // assembly only: all | static | pan | head
PAN  = 0;            // assembly only: pan angle, degrees
TILT = 0;            // assembly only: tilt angle, degrees (positive = front up)

// ---------------- Servo (MG996R, simplified as in the first design) ----------------
servo_l = 40.7;  servo_w = 20;  servo_h = 39.5;
servo_top  = 7.3;               // body top above the flange underside
servo_hx = 49;   servo_hz = 10; // flange hole spacing
horn_d = 21.4;   horn_pcd = 14; horn_t = 2.5; shaft_len = 6;
// NOTE: on the real servo the shaft is NOT in the middle of the body; shift the
// cut-outs with these offsets (along the servo's long axis, mm) after measuring.
pan_off  = 0;
tilt_off = 0;

// ---------------- Pedestal ----------------
ped_d = 140; ped_h = 64; ped_wall = 4; ped_floor = 4;
shelf_z = 44; shelf_t = 4;      // servo flange rests on the shelf top
gasket_w = 2.2; gasket_d = 1.6; // 2 mm silicone O-cord

// ---------------- Yoke ----------------
yb_t = 6;                       // yoke base plate
foot_t = 4;                     // arms foot plate
PZ = 62;                        // tilt axis height above the arms foot (local)
arm_t = 10; arm_in = 47; arm_hw = 45;

// ---------------- Capsule ----------------
cap_w = 70;

module ring(r1, r2, h) { difference() { cylinder(r = r2, h = h); translate([0, 0, -0.1]) cylinder(r = r1, h = h + 0.2); } }
module rcyl_y(r, y0, h) { translate([0, y0, 0]) rotate([-90, 0, 0]) cylinder(r = r, h = h); }   // along +Y from y0

// =====================================================================
// PEDESTAL (pan servo housing)
// =====================================================================
module pedestal() {
    difference() {
        union() {
            difference() {
                cylinder(d = ped_d, h = ped_h);
                translate([0, 0, ped_floor]) cylinder(r = ped_d / 2 - ped_wall, h = ped_h);
            }
            translate([0, 0, 54]) ring(58, ped_d / 2 - ped_wall + 0.1, 10);                 // screw ledge
            translate([0, 0, shelf_z - shelf_t]) cylinder(r = ped_d / 2 - ped_wall + 0.1, h = shelf_t);   // servo shelf
            for (a = [45:90:315]) rotate(a)                                                // mounting ears
                difference() {
                    hull() { translate([80, 0, 0]) cylinder(d = 16, h = 5); translate([66, 0, 0]) cylinder(d = 8, h = 5); }
                    translate([80, 0, -0.1]) cylinder(d = 4.5, h = 5.2);
                }
            translate([-ped_d / 2 - 6, -13, 7]) cube([9, 26, 26]);                          // flat pad for the PG7 gland
        }
        // servo cut-out and flange screws
        translate([pan_off, 0, shelf_z - shelf_t - 0.1]) {
            translate([-(servo_l + 0.6) / 2, -(servo_w + 0.6) / 2, 0]) cube([servo_l + 0.6, servo_w + 0.6, shelf_t + 0.2]);
            for (sx = [-1, 1], sy = [-1, 1]) translate([sx * servo_hx / 2, sy * servo_hz / 2, 0]) cylinder(d = 4.2, h = shelf_t + 0.2);
        }
        translate([0, 23, shelf_z - shelf_t - 0.1]) cylinder(d = 14, h = shelf_t + 0.2);     // cable up to the cap
        // gasket groove in the rim
        translate([0, 0, ped_h - gasket_d]) ring(ped_d / 2 - 5.1, ped_d / 2 - 2.9, gasket_d + 0.1);
        // cap screws (M3, self-tapping)
        for (a = [30:60:330]) rotate(a) translate([61, 0, ped_h - 8]) cylinder(d = 2.5, h = 8.1);
        // PG7 gland hole in the back wall
        translate([-ped_d / 2 - 8, 0, 20]) rotate([0, 90, 0]) cylinder(d = 12.5, h = 14);
    }
}

// =====================================================================
// PEDESTAL CAP
// =====================================================================
module cap() {
    difference() {
        union() {
            cylinder(d = ped_d, h = 4);
            ring(28, 31, 12);                                                              // labyrinth collar
        }
        translate([0, 0, -0.1]) cylinder(d = 36, h = 4.2);                                  // hub passes through here
        translate([0, 23, -0.1]) cylinder(d = 8, h = 4.2);                                  // cable
        for (a = [30:60:330]) rotate(a) translate([61, 0, -0.1]) cylinder(d = 3.4, h = 4.2);
    }
}

// =====================================================================
// YOKE BASE: rotates with the pan servo (print upside down)
// =====================================================================
module yoke_base() {
    difference() {
        union() {
            cylinder(d = 151, h = yb_t);
            translate([0, 0, -20.3]) cylinder(d = 30, h = 20.4);                            // hub to the pan horn
            translate([0, 0, -21.5]) ring(71.5, 75.5, 21.6);                                 // drip skirt
            translate([0, 0, -6.5]) ring(31.8, 35, 6.6);                                     // labyrinth ring
        }
        translate([0, 0, -20.4]) cylinder(d = horn_d, h = 2.9);                              // horn pocket
        for (a = [0:90:270]) rotate(a + 45) translate([horn_pcd / 2, 0, -17.6]) cylinder(d = 2.2, h = 8);   // blind horn screws
        translate([0, 22, -0.1]) cylinder(d = 12.5, h = yb_t + 0.2);                         // PG7 gland
        for (a = [90, 210, 330]) rotate(a) translate([66, 0, -0.1]) cylinder(d = 6, h = yb_t + 0.2);          // drains
        for (sx = [-1, 1], sy = [-1, 1]) translate([sx * 38, sy * 26, yb_t - 5]) cylinder(d = 2.5, h = 5.1);   // arms foot screws
    }
}

// =====================================================================
// YOKE ARMS (foot plate + two arms)
// =====================================================================
module arm_plate(y0) {
    hull() {
        translate([-arm_hw, y0, 0]) cube([2 * arm_hw, arm_t, foot_t]);
        for (sx = [-1, 1]) translate([sx * (arm_hw - 12), y0, PZ + 35 - 12]) rotate([-90, 0, 0]) cylinder(r = 12, h = arm_t);
    }
}
module yoke_arms() {
    difference() {
        union() {
            translate([-arm_hw, -57, 0]) cube([2 * arm_hw, 114, foot_t]);
            arm_plate(arm_in);          // left arm  (y 47..57), tilt servo
            arm_plate(-arm_in - arm_t); // right arm (y -57..-47), pivot pin
            translate([0, arm_in - 6.3, PZ]) rotate([-90, 0, 0]) ring(15.5, 17.5, 6.4);     // cup rings around the capsule bosses
            translate([0, -arm_in - 0.1, PZ]) rotate([-90, 0, 0]) ring(15.5, 17.5, 6.4);
        }
        // foot bolts and gland access
        for (sx = [-1, 1], sy = [-1, 1]) translate([sx * 38, sy * 26, -0.1]) cylinder(d = 3.2, h = foot_t + 0.2);
        translate([-12, 8, -0.1]) cube([24, 28, foot_t + 0.2]);
        // left arm: servo pocket (from the outer face y = 57), shaft hole, blind flange screws
        translate([tilt_off - (servo_l + 0.6) / 2, 57 - (servo_top - 2.5), PZ - (servo_w + 0.6) / 2]) cube([servo_l + 0.6, servo_top - 2.5 + 0.1, servo_w + 0.6]);
        translate([tilt_off, arm_in - 0.1, PZ]) rotate([-90, 0, 0]) cylinder(d = 8, h = arm_t + 0.2);
        for (sx = [-1, 1], sz = [-1, 1]) translate([tilt_off + sx * servo_hx / 2, 57 - 8, PZ + sz * servo_hz / 2]) rotate([-90, 0, 0]) cylinder(d = 3.4, h = 8.1);
        // gasket groove on the left arm outer face and cover screws
        translate([0, 57 - gasket_d, PZ]) difference() {
            translate([-36.6, 0, -25.6]) cube([73.2, gasket_d + 0.1, 51.2]);
            translate([-34.4, -0.1, -23.4]) cube([68.8, gasket_d + 0.3, 46.8]);
        }
        for (sx = [-1, 1], sz = [-1, 1]) translate([sx * 38.5, 57 - 8, PZ + sz * 25.5]) rotate([-90, 0, 0]) cylinder(d = 2.5, h = 8.1);
        // right arm: pivot pin hole through
        translate([0, -arm_in - arm_t - 0.1, PZ]) rotate([-90, 0, 0]) cylinder(d = 8.2, h = arm_t + 0.2);
    }
}

// =====================================================================
// YOKE COVER over the tilt servo (origin: arm outer face y = 57, centered on the tilt axis)
// =====================================================================
module yoke_cover() {
    difference() {
        union() {
            translate([-33, 0, -22]) cube([66, 42, 44]);
            translate([-42, 0, -29]) cube([84, 4, 58]);                                       // flange
            translate([0, 24, -19.1]) cylinder(d = 22, h = 2.2);                              // gland pad inside
        }
        translate([-30, -0.1, -19]) cube([60, 38.1, 38]);                                     // cavity
        for (sx = [-1, 1], sz = [-1, 1]) translate([sx * 38.5, -0.1, sz * 25.5]) rotate([-90, 0, 0]) cylinder(d = 3.4, h = 4.2);
        translate([0, 24, -22.1]) cylinder(d = 12.5, h = 6);                                  // PG7 gland on the underside
    }
}

// =====================================================================
// CAPSULE (origin on the tilt axis; camera looks +X)
// =====================================================================
module capsule() {
    difference() {
        union() {
            hull() {
                translate([-50, -35, -30]) cube([10, 70, 60]);
                for (z = [-20, 20]) translate([50, 35, z]) rotate([90, 0, 0]) cylinder(r = 10, h = 70);
            }
            translate([-50, -43, -34]) cube([5, 86, 68]);                                     // rear flange for the lid
            // rain hood with drip edge
            translate([-20, -38, 29]) cube([95, 76, 3.5]);
            translate([72, -38, 22]) cube([3, 76, 10.5]);
            // trunnion bosses
            rcyl_y(15, 34.9, 11.3);
            rcyl_y(15, -43.7, 8.8);
            translate([0, -59.5, 0]) rotate([-90, 0, 0]) cylinder(d = 8, h = 17);               // pivot stub (right)
            // nozzle and laser bosses (the barrel)
            translate([56, -8, -17.5]) rotate([0, 90, 0]) cylinder(d = 16, h = 18);
            translate([56, 12, -17.5]) rotate([0, 90, 0]) cylinder(d = 14, h = 15);
            // camera shelf and laser support
            translate([28, -31, -10]) cube([26, 62, 3]);
            translate([30, 6, -25]) cube([8, 12, 14]);
        }
        // cavity (open at the rear)
        translate([-51, -31, -24]) cube([105, 62, 48]);
        // front window aperture and acrylic recess
        translate([53.9, -20, -3]) cube([8, 40, 21]);
        translate([57.8, -25, -8]) cube([4, 50, 31]);
        // nozzle and laser bores
        translate([50, -8, -17.5]) rotate([0, 90, 0]) cylinder(d = 8.4, h = 30);
        translate([30, 12, -17.5]) rotate([0, 90, 0]) cylinder(d = 6.6, h = 45);
        // horn pocket on the left boss, 4 blind screw holes
        translate([0, 43.7, 0]) rotate([-90, 0, 0]) cylinder(d = horn_d, h = 3);
        for (a = [0:90:270]) rotate([0, 0, 0]) translate([horn_pcd / 2 * cos(a + 45), 37.7, horn_pcd / 2 * sin(a + 45)]) rotate([-90, 0, 0]) cylinder(d = 2.2, h = 6.1);
        // M3 end hole in the pivot stub
        translate([0, -59.6, 0]) rotate([-90, 0, 0]) cylinder(d = 2.5, h = 10);
        // gasket groove and screw holes on the rear flange
        translate([-50.1, 0, 0]) difference() {
            translate([0, -36.1, -30.1]) cube([gasket_d + 0.1, 72.2, 60.2]);
            translate([-0.1, -33.9, -27.9]) cube([gasket_d + 0.3, 67.8, 55.8]);
        }
        for (sy = [-1, 1], sz = [-1, 1]) translate([-50.1, sy * 39, sz * 30.5]) rotate([0, 90, 0]) cylinder(d = 2.5, h = 8);
    }
    // camera retaining tabs
    for (sy = [-1, 1], x = [36, 48]) translate([x, sy * 29 - 2, 22.5]) cube([4, 4, 1.7]);
}

// =====================================================================
// CAPSULE LID (origin: inner face, plate toward -X)
// =====================================================================
module lid() {
    difference() {
        translate([-4, -43, -34]) cube([4, 86, 68]);
        for (sy = [-1, 1], sz = [-1, 1]) translate([-4.1, sy * 39, sz * 30.5]) rotate([0, 90, 0]) cylinder(d = 3.4, h = 4.2);
        translate([-4.1, 15, 12]) rotate([0, 90, 0]) cylinder(d = 12.5, h = 4.2);              // PG7 cable gland
        translate([-4.1, -8, -17.5]) rotate([0, 90, 0]) cylinder(d = 8.4, h = 4.2);            // nozzle tube
    }
}

// =====================================================================
// Assembly dummies (not for printing)
// =====================================================================
module servo_dummy() {
    color("dimgray") {
        translate([-servo_l / 2, -servo_w / 2, -(servo_h - servo_top)]) cube([servo_l, servo_w, servo_h]);
        translate([-27.5, -servo_w / 2, 0]) cube([55, servo_w, 2.5]);
        translate([0, 0, servo_top]) cylinder(d = 6, h = shaft_len);
        translate([0, 0, servo_top + shaft_len]) cylinder(d = 21, h = horn_t);
    }
}

module assembly() {
    if (ASM == "all" || ASM == "static") {
        pedestal();
        translate([pan_off, 0, shelf_z]) servo_dummy();
        translate([0, 0, 64]) cap();
    }
    rotate([0, 0, PAN]) {
        if (ASM == "all" || ASM == "pan") {
            translate([0, 0, 77.5]) yoke_base();
            translate([0, 0, 83.5]) yoke_arms();
            translate([0, 57, 83.5 + PZ]) yoke_cover();
            translate([tilt_off, 59.5, 83.5 + PZ]) rotate([90, 0, 0]) servo_dummy();
        }
        if (ASM == "all" || ASM == "head")
        translate([0, 0, 83.5 + PZ]) rotate([0, -TILT, 0]) {
            capsule();
            translate([-50, 0, 0]) lid();
            color("black") translate([30, -30, -7]) cube([24, 60, 29]);
            color("silver") translate([-54, -8, -17.5]) rotate([0, 90, 0]) cylinder(d = 8.2, h = 138);
            color("crimson") translate([30, 12, -17.5]) rotate([0, 90, 0]) cylinder(d = 6.4, h = 42);
        }
    }
}

if (PART == "pedestal")   pedestal();
if (PART == "cap")        cap();
if (PART == "yoke_base")  yoke_base();
if (PART == "yoke_arms")  yoke_arms();
if (PART == "yoke_cover") yoke_cover();
if (PART == "capsule")    capsule();
if (PART == "lid")        lid();
if (PART == "assembly")   assembly();
