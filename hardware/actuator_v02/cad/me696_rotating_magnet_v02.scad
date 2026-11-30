// ME696 Rotating Permanent Magnet Actuator v0.2 (30 Nov 2026)
// Adaptation inspired by Salehi et al. (2024), Micromachines 15(1), 112.
// NOT the published authors' mechanical CAD. Not yet fit-tested or safety-certified.
// Units: mm. Models are parametric FIRST-PRINT prototypes only.
// Print parts with: openscad -o output.stl -D 'part="magnet_cup"' thisfile.scad
$fn=64;
part="layout";  // magnet_cup, magnet_lid, servo_stand, magnet_fit_coupon,
                // servo_window_coupon, layout

// BASELINE ASSUMPTIONS FROM USER PHOTOS, PUBLISHED SERVO ENVELOPES
magnet_side=19.05;                 // nominal 3/4 inch magnet, actual size to verify
magnet_clearance_per_side=0.55;   // FIRST FIT only; depends on printer
magnet_inner=magnet_side+2*magnet_clearance_per_side; // 20.15
cup_outside=39;
cup_floor=8.0;
cup_cavity_depth=20.6;
cup_total_height=cup_floor+cup_cavity_depth;
lid_thickness=3.6;
lid_register_height=0.55;          // must not crush magnet; verify actual gap
lid_register_size=magnet_inner-0.35;
lid_bolt_xy=15.4;                  // center offsets from cube center
lid_clearance_d=3.3;               // M3 through hole
cup_thread_pilot_d=2.45;           // M3 self-tapping plastic screw trial: TEST FIRST
cup_pilot_depth=13;                // blind screw pilot, does not pass through cup
horn_slot_inner_r=6.6;
horn_slot_outer_r=12.9;
horn_bolt_clearance=2.7;           // ~M2.5: verify hardware
horn_head_clearance=5.2;            // low-profile head recess
horn_head_recess_depth=1.8;
horn_center_access_d=5.3;          // aligns with servo horn center screw

// SERVO STAND: INJORA SIZE PROVISIONAL. Requires horn and servo physical fit.
stand_base_x=112;
stand_base_y=92;
stand_base_t=7;
stand_wall_x=88;
stand_wall_t=7;
stand_wall_h=110;
stand_wall_y=21;
servo_aperture_x=44.5;            // main housing ~40.5, allowance for insertion
servo_aperture_z=24.0;            // main housing width ~20
servo_center_z=76;
servo_mount_x=28.0;               // slotted mounting ears ±28: check actual spacing
servo_mount_z=6.0;
servo_slot_length=12.0;            // adjustable to ear spacing ~48-56 mm
servo_mount_d=3.8;

module capsule2d(total_length,d) {
  hull() {
    translate([-(total_length-d)/2,0]) circle(d=d);
    translate([(total_length-d)/2,0]) circle(d=d);
  }
}
module radial_hole2d(rlo,rhi,width) {
  translate([(rlo+rhi)/2,0]) capsule2d(rhi-rlo+width,width);
}

module magnet_cup() {
  difference() {
    translate([-cup_outside/2,-cup_outside/2,0])
      cube([cup_outside,cup_outside,cup_total_height]);
    // OPEN TOP magnetic cube cavity, approximately square
    translate([-magnet_inner/2,-magnet_inner/2,cup_floor])
      cube([magnet_inner,magnet_inner,cup_cavity_depth+0.1]);
    // Four blind pilot holes for lid screws, within thick corner walls.
    for(x=[-lid_bolt_xy,lid_bolt_xy]) for(y=[-lid_bolt_xy,lid_bolt_xy])
      translate([x,y,cup_total_height-cup_pilot_depth])
        cylinder(h=cup_pilot_depth+0.15,d=cup_thread_pilot_d);
    // Horn attachment slots pass through cup floor. Fit against actual horn FIRST.
    for(a=[0,90,180,270]) {
      rotate([0,0,a]) translate([0,0,-0.1])
        linear_extrude(height=cup_floor+0.2)
          radial_hole2d(horn_slot_inner_r,horn_slot_outer_r,horn_bolt_clearance);
      // Recess small screw heads so the cube does not rest on metal heads.
      rotate([0,0,a]) translate([0,0,cup_floor-horn_head_recess_depth])
        linear_extrude(height=horn_head_recess_depth+0.1)
          radial_hole2d(horn_slot_inner_r,horn_slot_outer_r,horn_head_clearance);
    }
    // Access for original servo-horn center screw (install horn before magnet).
    translate([0,0,-0.1]) cylinder(h=cup_floor+0.2,d=horn_center_access_d);
  }
}
module magnet_lid() {
  difference() {
    union() {
      translate([-cup_outside/2,-cup_outside/2,0])
        cube([cup_outside,cup_outside,lid_thickness]);
      translate([-lid_register_size/2,-lid_register_size/2,lid_thickness])
        cube([lid_register_size,lid_register_size,lid_register_height]);
    }
    for(x=[-lid_bolt_xy,lid_bolt_xy]) for(y=[-lid_bolt_xy,lid_bolt_xy])
      translate([x,y,-0.1])
        cylinder(h=lid_thickness+lid_register_height+0.25,d=lid_clearance_d);
  }
}
module servo_stand(){
  difference() {
    union() {
      // Base plate at z=0, output shaft and magnet point to NEGATIVE y.
      translate([-stand_base_x/2,-35,0])
        cube([stand_base_x,stand_base_y,stand_base_t]);
      // Upright x-z plate. The motor enters the aperture from behind (+y).
      translate([-stand_wall_x/2,stand_wall_y,stand_base_t])
        cube([stand_wall_x,stand_wall_t,stand_wall_h]);
      // L-shaped gussets outside the motor envelope.
      for(x=[-38,32]) translate([x,0,0])
        rotate([90,0,90]) linear_extrude(height=6)
          polygon(points=[[stand_base_t,stand_wall_y+stand_wall_t],
                          [stand_base_t,stand_wall_y+stand_wall_t+30],
                          [stand_base_t+61,stand_wall_y+stand_wall_t]]);
    }
    // Rectangle through the wall where servo housing passes (not final fit).
    translate([-servo_aperture_x/2,stand_wall_y-0.5,
               stand_base_t+servo_center_z-servo_aperture_z/2])
      cube([servo_aperture_x,stand_wall_t+1,servo_aperture_z]);
    // Servo mounting slots, left and right, two rows each.
    for(x=[-servo_mount_x,servo_mount_x]) for(z=[-servo_mount_z,servo_mount_z])
      translate([x,stand_wall_y-0.4,stand_base_t+servo_center_z+z])
        rotate([90,0,0]) linear_extrude(height=stand_wall_t+1)
          capsule2d(servo_slot_length,servo_mount_d);
    // Base attachment slots allow clamping / wood screws.
    for(x=[-46,46]) for(y=[-23,46])
      translate([x,y,-0.1]) linear_extrude(height=stand_base_t+0.2)
        capsule2d(13,4.4);
  }
}
module magnet_fit_coupon(){
  // Small quick-print gauge: only tests 20.15 mm square cavity tolerance.
  difference(){
    translate([-14,-14,0]) cube([28,28,8]);
    translate([-magnet_inner/2,-magnet_inner/2,2])
      cube([magnet_inner,magnet_inner,6.2]);
  }
}
module servo_window_coupon(){
  // Fit test for 40.5 x 20 servo top-face and adjustable ear mount.
  difference(){
    translate([-42,-20,0]) cube([84,40,4]);
    translate([-servo_aperture_x/2,-servo_aperture_z/2,-0.1])
      cube([servo_aperture_x,servo_aperture_z,4.2]);
    for(x=[-servo_mount_x,servo_mount_x]) for(y=[-servo_mount_z,servo_mount_z])
      translate([x,y,-0.1]) linear_extrude(height=4.2)
        capsule2d(servo_slot_length,servo_mount_d);
  }
}
module servo_proxy(){
  // Visualization only. Not a component to print.
  color([0.18,0.22,0.28]) translate([-20.25,stand_wall_y+4,
    stand_base_t+servo_center_z-10]) cube([40.5,40,20]);
  color([0.70,0.73,0.75]) translate([-10,stand_wall_y-8,
    stand_base_t+servo_center_z]) rotate([-90,0,0]) cylinder(d=6,h=12);
}
module layout(){
  color([0.72,0.76,0.82]) servo_stand();
  servo_proxy();
  // Magnet cup shown away from shaft in a print-layout / exploded arrangement.
  color([0.86,0.36,0.29]) translate([0,-84,55]) magnet_cup();
  color([0.81,0.82,0.87]) translate([0,-84,95]) magnet_lid();
  color([0.33,0.65,0.64]) translate([67,22,0]) magnet_fit_coupon();
  color([0.84,0.70,0.31]) translate([-64,-76,0]) servo_window_coupon();
}
if (part=="magnet_cup") magnet_cup();
else if (part=="magnet_lid") magnet_lid();
else if (part=="servo_stand") servo_stand();
else if (part=="magnet_fit_coupon") magnet_fit_coupon();
else if (part=="servo_window_coupon") servo_window_coupon();
else layout();
